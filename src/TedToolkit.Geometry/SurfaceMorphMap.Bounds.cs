// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts enclose_box and enclose_jet in SolidCore's deform/surface_map.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

/// <summary>Componentwise enclosures of the three columns of a spatial map's Jacobian.</summary>
/// <param name="AlongX">Bounds for the derivative with respect to the source X coordinate.</param>
/// <param name="AlongY">Bounds for the derivative with respect to the source Y coordinate.</param>
/// <param name="AlongZ">Bounds for the derivative with respect to the source Z coordinate.</param>
public readonly record struct SurfaceMorphJacobianBounds(Bounds3d AlongX, Bounds3d AlongY, Bounds3d AlongZ);

public sealed partial class SurfaceMorphMap
{
    /// <summary>Bounds the images of all points in a model-space box.</summary>
    /// <param name="source">A finite, ordered model-space box.</param>
    /// <param name="mapped">An outward enclosure of the mapped points on success, or the default value.</param>
    /// <returns>True if the box can be certified for the chosen projection and target.</returns>
    /// <remarks>Supports an inactive morph or an unclamped projection to a planar base, with either offset mode on a
    /// planar or spline target. The normal mode requires a provably regular target chart over the projected window.</remarks>
    public bool TryEncloseMappedBounds(Bounds3d source, out Bounds3d mapped)
    {
        mapped = default;
        if (!TryReadBox(source, out var input))
            return false;
        if (_options.Scale == 0)
        {
            mapped = source;
            return true;
        }

        if (!TryEncloseProjection(input, strict: false, out var projection))
            return false;
        var target = projection.TargetParameters;
        if (!TryEncloseTarget(target, SurfaceCertification.ChartJet.Point, out var targetPoint))
            return false;
        var basePoint = EnclosePlane(projection.Plane, projection.BaseParameters);
        var displacement = targetPoint - basePoint;
        if (_options.OffsetMode == SurfaceMorphOffsetMode.NormalToNormal)
        {
            if (!TryEncloseDirections(projection, out var direction, out var normalDifference))
                return false;
            var height = (input - basePoint).Dot(direction);
            displacement += normalDifference * height;
        }

        var output = input + displacement * _options.Scale;
        if (!output.IsFinite)
            return false;
        mapped = ToBounds(output);
        return true;
    }

    /// <summary>Bounds the spatial derivatives of the morph throughout a finite box.</summary>
    /// <param name="source">A finite, ordered model-space box.</param>
    /// <param name="jacobian">The three derivative columns on success, or the default value.</param>
    /// <returns>True if the input lies in a region where the supported map is continuously differentiable.</returns>
    /// <remarks>Supports an inactive morph or a base projection strictly inside a plane chart. The target may be a plane
    /// or, for translation mode, a spline chart with continuous first partials across the projected window.</remarks>
    public bool TryEncloseJacobian(Bounds3d source, out SurfaceMorphJacobianBounds jacobian)
    {
        jacobian = default;
        if (!TryReadBox(source, out var input))
            return false;
        if (_options.Scale == 0)
        {
            jacobian = new(new Bounds3d(new Point3d(1, 0, 0)), new Bounds3d(new Point3d(0, 1, 0)),
                new Bounds3d(new Point3d(0, 0, 1)));
            return true;
        }

        if (!TryEncloseProjection(input, strict: true, out var projection))
            return false;
        var target = projection.TargetParameters;
        var direction = default(RoundedVector3d);
        var normalDifference = default(RoundedVector3d);
        if (_options.OffsetMode == SurfaceMorphOffsetMode.NormalToNormal &&
            (_targetSurface is not PlanarSurface3d || !TryEncloseDirections(projection, out direction, out normalDifference)))
            return false;
        if (_targetSurface is BSplineSurface spline &&
            (CrossesIrregularKnot(spline.KnotsU, spline.DegreeU, target.U) ||
             CrossesIrregularKnot(spline.KnotsV, spline.DegreeV, target.V)))
            return false;
        if (!TryEncloseTarget(target, SurfaceCertification.ChartJet.PartialU, out var targetU) ||
            !TryEncloseTarget(target, SurfaceCertification.ChartJet.PartialV, out var targetV))
            return false;

        var targetSourceU = _options.SwapUV
            ? targetV * ParameterScale(_targetDomain.Height, _baseDomain.Width, _options.FlipV)
            : targetU * ParameterScale(_targetDomain.Width, _baseDomain.Width, _options.FlipU);
        var targetSourceV = _options.SwapUV
            ? targetU * ParameterScale(_targetDomain.Width, _baseDomain.Height, _options.FlipU)
            : targetV * ParameterScale(_targetDomain.Height, _baseDomain.Height, _options.FlipV);
        var baseU = new RoundedVector3d(projection.Plane.AxisU);
        var baseV = new RoundedVector3d(projection.Plane.AxisV);
        var gradientU = projection.GradientU;
        var gradientV = projection.GradientV;
        var x = EncloseColumn(new Vector3d(1, 0, 0), gradientU.X, gradientV.X);
        var y = EncloseColumn(new Vector3d(0, 1, 0), gradientU.Y, gradientV.Y);
        var z = EncloseColumn(new Vector3d(0, 0, 1), gradientU.Z, gradientV.Z);
        if (!x.IsFinite || !y.IsFinite || !z.IsFinite)
            return false;
        jacobian = new(ToBounds(x), ToBounds(y), ToBounds(z));
        return true;

        static Interval ParameterScale(double targetLength, double baseLength, bool flip) =>
            (Interval)(flip ? -targetLength : targetLength) / baseLength;

        RoundedVector3d EncloseColumn(Vector3d axis, Interval du, Interval dv)
        {
            var unit = new RoundedVector3d(axis);
            var baseDerivative = baseU * du + baseV * dv;
            var targetDerivative = targetSourceU * du + targetSourceV * dv;
            var heightDerivative = (unit - baseDerivative).Dot(direction);
            return unit + (targetDerivative - baseDerivative + normalDifference * heightDerivative) * _options.Scale;
        }
    }

    private bool TryEncloseProjection(RoundedVector3d input, bool strict, out PlanarMorphProjection projection)
    {
        projection = default;
        if (_baseSurface is not PlanarSurface3d plane || !TryReadProjectionGradients(plane, out var gradientU, out var gradientV))
            return false;
        var delta = input - new RoundedVector3d(plane.Origin);
        var u = gradientU.Dot(delta);
        var v = gradientV.Dot(delta);
        if (!Includes(_baseDomain.U, u, strict) || !Includes(_baseDomain.V, v, strict))
            return false;

        var normalizedU = (u - _baseDomain.Min.X) / _baseDomain.Width;
        var normalizedV = (v - _baseDomain.Min.Y) / _baseDomain.Height;
        if (_options.SwapUV)
            (normalizedU, normalizedV) = (normalizedV, normalizedU);
        var targetU = MapAxis(normalizedU, _targetDomain.U, _options.FlipU);
        var targetV = MapAxis(normalizedV, _targetDomain.V, _options.FlipV);
        if (!targetU.IsFinite || !targetV.IsFinite)
            return false;
        projection = new(plane, (u, v), (targetU, targetV), gradientU, gradientV);
        return true;

        static bool Includes(ParameterInterval domain, Interval range, bool strict) =>
            range.IsFinite && (strict ? domain.Min < range.Low && range.High < domain.Max :
                domain.Min <= range.Low && range.High <= domain.Max);

        static Interval MapAxis(Interval normalized, ParameterInterval domain, bool flip)
        {
            if (flip)
                normalized = (Interval)1 - normalized;
            var range = (Interval)domain.Min + normalized * domain.Length;
            return new(domain.Clamp(range.Low), domain.Clamp(range.High));
        }
    }

    private bool TryEncloseTarget((Interval U, Interval V) uv, SurfaceCertification.ChartJet component,
        out RoundedVector3d value)
    {
        value = default;
        if (_targetSurface is PlanarSurface3d plane)
        {
            value = component switch
            {
                SurfaceCertification.ChartJet.PartialU => new(plane.AxisU),
                SurfaceCertification.ChartJet.PartialV => new(plane.AxisV),
                _ => EnclosePlane(plane, uv),
            };
            return value.IsFinite;
        }
        return _targetSurface is BSplineSurface spline && InsideActiveChart(spline, uv) &&
            SurfaceCertification.TryEncloseChartJet(spline, uv.U, uv.V, component, out value);
    }

    private bool TryEncloseDirections(PlanarMorphProjection projection, out RoundedVector3d direction,
        out RoundedVector3d normalDifference)
    {
        direction = normalDifference = default;
        var uv = projection.TargetParameters;
        if (!SurfaceCertification.TryEncloseNormal(_targetSurface, uv.U, uv.V, !_options.TargetForward, out var normal,
            includeBothLimits: true))
            return false;
        if (_directional is { } directional)
            direction = new(directional.Direction);
        else if (!SurfaceCertification.TryEncloseNormal(projection.Plane, default, default, !_options.BaseForward, out direction))
            return false;
        normalDifference = normal - direction;
        return normalDifference.IsFinite;
    }

    private static bool CrossesIrregularKnot(ReadOnlySpan<double> knots, int degree, Interval range, bool positionOnly = false)
    {
        var activeStart = knots[degree];
        var activeEnd = knots[knots.Length - degree - 1];
        for (var first = degree + 1; first < knots.Length - degree - 1;)
        {
            var knot = knots[first];
            if (knot > range.High || knot >= activeEnd)
                break;
            var next = first + 1;
            while (knots[next] == knot)
                next++;
            if (knot > activeStart && knot >= range.Low && next - first >= (positionOnly ? degree + 1 : degree))
                return true;
            first = next;
        }
        return false;
    }

    private static bool InsideActiveChart(BSplineSurface surface, (Interval U, Interval V) uv)
    {
        var bounds = surface.ActiveSurfaceBounds;
        return bounds.U.Contains(uv.U.Low) && bounds.U.Contains(uv.U.High) &&
            bounds.V.Contains(uv.V.Low) && bounds.V.Contains(uv.V.High);
    }

    private static RoundedVector3d EnclosePlane(PlanarSurface3d plane, (Interval U, Interval V) uv) =>
        new RoundedVector3d(plane.Origin) + new RoundedVector3d(plane.AxisU) * uv.U + new RoundedVector3d(plane.AxisV) * uv.V;

    private static bool TryReadBox(Bounds3d bounds, out RoundedVector3d range)
    {
        range = ReadBox(bounds);
        return range.X.IsFinite && range.Y.IsFinite && range.Z.IsFinite;
    }

    private static RoundedVector3d ReadBox(Bounds3d bounds)
    {
        var (min, max) = (bounds.Min, bounds.Max);
        return new(new(min.X, max.X), new(min.Y, max.Y), new(min.Z, max.Z));
    }

    private static RoundedVector3d ApplyJacobian(SurfaceMorphJacobianBounds jacobian, RoundedVector3d derivative) =>
        ReadBox(jacobian.AlongX) * derivative.X + ReadBox(jacobian.AlongY) * derivative.Y + ReadBox(jacobian.AlongZ) * derivative.Z;

    private static Bounds3d ToBounds(RoundedVector3d range) =>
        new(range.X.Low, range.Y.Low, range.Z.Low, range.X.High, range.Y.High, range.Z.High);

    private readonly record struct PlanarMorphProjection(PlanarSurface3d Plane, (Interval U, Interval V) BaseParameters,
        (Interval U, Interval V) TargetParameters, RoundedVector3d GradientU, RoundedVector3d GradientV);
}
