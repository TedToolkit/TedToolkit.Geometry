// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's query/normal.rs for affine planes and tensor-product control nets.

using static TedToolkit.Geometry.SplineKnotSide;

namespace TedToolkit.Geometry;

/// <summary>A surface normal with a proved Euclidean error bound.</summary>
/// <param name="Direction">The evaluated unit direction in the requested sense.</param>
/// <param name="ErrorBound">An upper bound on the distance to the exact unit normal, less than one.</param>
public readonly record struct CertifiedSurfaceNormal(Vector3d Direction, double ErrorBound);

/// <summary>Encloses surface points and measures normal error from the stored geometric definition.</summary>
/// <remarks>Supports affine planes, Cartesian and homogeneous spline nets, ball patches, and linear
/// extrusions of lines, polylines, parabolas, and supported splines.
/// Spline certificates use the left limit at an interior knot and the in-domain span at an endpoint.</remarks>
public static partial class SurfaceCertification
{
    /// <summary>Encloses the exact point defined by the surface at the supplied parameters.</summary>
    /// <param name="surface">The surface to evaluate.</param>
    /// <param name="parameters">Finite UV parameters in the surface's own chart.</param>
    /// <param name="bounds">Outward coordinate bounds on success, or empty.</param>
    /// <returns>True when the supported definition and its finite point can be enclosed.</returns>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    public static bool TryGetPointBounds(this ISurface3d surface, Point2d parameters, out Bounds3d bounds)
    {
        ArgumentNullException.ThrowIfNull(surface);
        bounds = default;
        if (!IsFinite(parameters))
            return false;

        RoundedVector3d point;
        if (surface is PlanarSurface3d plane)
            point = new RoundedVector3d(plane.Origin) + new RoundedVector3d(plane.AxisU) * parameters.X +
                new RoundedVector3d(plane.AxisV) * parameters.Y;
        else if (surface is LinearExtrusionSurface3d extrusion)
        {
            if (!TryEncloseExtrusion(extrusion, parameters, firstPartial: false, out point, out _))
                return false;
        }
        else
        {
            if (!TryReadJet(surface, parameters, firstPartials: false, out var jet))
                return false;
            point = jet.Origin + (jet.Rational ? ReadVector(jet.Point) / jet.Point.Weight : ReadVector(jet.Point));
        }
        if (!point.IsFinite)
            return false;
        bounds = new(point.X.Low, point.Y.Low, point.Z.Low, point.X.High, point.Y.High, point.Z.High);
        return true;
    }

    /// <summary>Evaluates and certifies a surface's unit normal.</summary>
    /// <param name="surface">The surface to evaluate.</param>
    /// <param name="parameters">Finite UV parameters in the surface's own chart.</param>
    /// <param name="normal">The certified evaluated normal on success.</param>
    /// <param name="reversed">True to use the opposite of the surface's parameter orientation.</param>
    /// <returns>True when there is a proved regular normal and a finite error bound below one.</returns>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    public static bool TryGetCertifiedNormal(this ISurface3d surface, Point2d parameters,
        out CertifiedSurfaceNormal normal, bool reversed = false)
    {
        ArgumentNullException.ThrowIfNull(surface);
        normal = default;
        if (!TryEncloseUnitNormal(surface, parameters, reversed, out var exact) ||
            !TryEvaluateDirection(surface, parameters, out var direction))
            return false;
        if (reversed)
            direction = direction.Scale(-1);
        if (!TryMeasureError(exact, direction, out var error))
            return false;
        normal = new(direction, error);
        return true;
    }

    /// <summary>Bounds the distance from a supplied vector to the exact unit normal in the requested sense.</summary>
    /// <param name="surface">The surface defining the normal.</param>
    /// <param name="parameters">Finite UV parameters in the surface's own chart.</param>
    /// <param name="value">The finite vector to measure. Its length can differ from one.</param>
    /// <param name="errorBound">The upper bound on the Euclidean error on success.</param>
    /// <param name="reversed">True to measure against the opposite surface orientation.</param>
    /// <returns>True when the requested normal exists and the error is proved below one.</returns>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    public static bool TryCertifyNormal(this ISurface3d surface, Point2d parameters, Vector3d value,
        out double errorBound, bool reversed = false)
    {
        ArgumentNullException.ThrowIfNull(surface);
        errorBound = 0;
        return value.IsFinite && TryEncloseUnitNormal(surface, parameters, reversed, out var exact) &&
            TryMeasureError(exact, value, out errorBound);
    }

    private static bool IsFinite(Point2d point) => double.IsFinite(point.X) && double.IsFinite(point.Y);

    private static bool TryMeasureError(RoundedVector3d exact, Vector3d candidate, out double error)
    {
        error = 0;
        var upper = (new RoundedVector3d(candidate) - exact).Length().High;
        if (!(upper >= 0 && upper < 1))
            return false;
        error = upper;
        return true;
    }

    private static bool TryEncloseUnitNormal(ISurface3d surface, Point2d uv, bool reversed, out RoundedVector3d unit)
    {
        unit = default;
        if (!IsFinite(uv))
            return false;
        RoundedVector3d cross;
        if (surface is PlanarSurface3d plane)
            cross = new RoundedVector3d(plane.AxisU).Cross(new(plane.AxisV));
        else if (surface is LinearExtrusionSurface3d extrusion)
        {
            if (!TryEncloseExtrusion(extrusion, uv, firstPartial: true, out _, out var tangent))
                return false;
            cross = tangent.Cross(new(extrusion.TranslationPerUnit));
        }
        else
        {
            if (!TryReadJet(surface, uv, firstPartials: true, out var jet))
                return false;
            cross = jet.Tangent(jet.U).Cross(jet.Tangent(jet.V));
        }

        return TryNormalizeEnclosure(cross, reversed, out unit);
    }

    private static bool TryEvaluateDirection(ISurface3d surface, Point2d uv, out Vector3d direction)
    {
        direction = default;
        try
        {
            if (surface is BallPatchSurface3d patch)
                surface = patch.Spline;
            if (surface is BSplineSurface spline)
                return spline.TryEvaluateNormal(uv.X, uv.Y, out direction, Left, Left);
            var (u, v) = surface switch
            {
                PlanarSurface3d plane => (plane.AxisU, plane.AxisV),
                HomogeneousBSplineSurface h => ReadTangents(h, uv),
                LinearExtrusionSurface3d extrusion => (extrusion.Profile.EvaluateJet(uv.X, Left).FirstDerivative, extrusion.TranslationPerUnit),
                _ => default,
            };
            return u.TryNormalizeDirection(out var a) && v.TryNormalizeDirection(out var b) &&
                a.Cross(b).TryNormalizeDirection(out direction);
        }
        catch (ArithmeticException)
        {
            return false;
        }

        static (Vector3d, Vector3d) ReadTangents(HomogeneousBSplineSurface surface, Point2d uv)
        {
            var (_, u, v) = surface.EvaluateWithDerivatives(uv.X, uv.Y, Left, Left);
            return (u, v);
        }
    }

    private static bool TryReadJet(ISurface3d surface, Point2d uv, bool firstPartials, out NetJet jet)
    {
        if (surface is BallPatchSurface3d patch)
            surface = patch.Spline;
        if (surface is BSplineSurface spline)
            return TryReadJet(spline.KnotsU, spline.KnotsV, spline.DegreeU, spline.DegreeV, spline.ControlPoints,
                spline.Weights, [], uv, firstPartials, out jet);
        if (surface is HomogeneousBSplineSurface homogeneous)
            return TryReadJet(homogeneous.KnotsU, homogeneous.KnotsV, homogeneous.DegreeU, homogeneous.DegreeV, [], [],
                homogeneous.ControlPoints, uv, firstPartials, out jet);
        jet = default;
        return false;
    }

    internal static bool TryReadJacobianUpperBound(BSplineSurface surface, int spanU, int spanV,
        RoundedInterval rangeU, RoundedInterval rangeV, out double bound)
    {
        bound = 0;
        var ku = surface.KnotsU;
        var kv = surface.KnotsV;
        var u = new RoundedInterval(Math.Max(rangeU.Low, ku[spanU]), Math.Min(rangeU.High, ku[spanU + 1]));
        var v = new RoundedInterval(Math.Max(rangeV.Low, kv[spanV]), Math.Min(rangeV.High, kv[spanV + 1]));
        if (!u.IsFinite || !v.IsFinite || !TryReadJet(ku, kv, surface.DegreeU, surface.DegreeV,
                surface.ControlPoints, surface.Weights, [], u, v, spanU, spanV, firstPartials: true, out var jet))
            return false;
        var denominator = jet.Rational ? jet.Point.Weight.Square() : (RoundedInterval)1;
        var du = jet.Tangent(jet.U) / denominator;
        var dv = jet.Tangent(jet.V) / denominator;
        var square = du.LengthSquared() + dv.LengthSquared();
        bound = square == default ? 0 : Math.BitIncrement(Math.Sqrt(square.High));
        return double.IsFinite(bound);
    }

    private static bool TryReadJet(ReadOnlySpan<double> knotsU, ReadOnlySpan<double> knotsV, int degreeU, int degreeV,
        ReadOnlySpan<Point3d> points, ReadOnlySpan<double> weights, ReadOnlySpan<HomogeneousPoint3d> homogeneous,
        Point2d uv, bool firstPartials, out NetJet jet)
    {
        var spanU = SplineBasis.FindSpan(knotsU, degreeU, uv.X, Left);
        var spanV = SplineBasis.FindSpan(knotsV, degreeV, uv.Y, Left);
        return TryReadJet(knotsU, knotsV, degreeU, degreeV, points, weights, homogeneous,
            uv.X, uv.Y, spanU, spanV, firstPartials, out jet);
    }

    private static bool TryReadJet(ReadOnlySpan<double> knotsU, ReadOnlySpan<double> knotsV, int degreeU, int degreeV,
        ReadOnlySpan<Point3d> points, ReadOnlySpan<double> weights, ReadOnlySpan<HomogeneousPoint3d> homogeneous,
        RoundedInterval uBounds, RoundedInterval vBounds, int spanU, int spanV, bool firstPartials, out NetJet jet,
        bool continueOuter = false, bool secondPartials = false, bool allowSignedWeights = false)
    {
        jet = default;
        var u = new RoundedInterval[degreeU + 1];
        var v = new RoundedInterval[degreeV + 1];
        var du = firstPartials ? new RoundedInterval[u.Length] : [];
        var dv = firstPartials ? new RoundedInterval[v.Length] : [];
        var ddu = secondPartials ? new RoundedInterval[u.Length] : [];
        var ddv = secondPartials ? new RoundedInterval[v.Length] : [];
        if (!TryReadBasis(knotsU, spanU, uBounds, u, du, out var firstU, continueOuter) ||
            !TryReadBasis(knotsV, spanV, vBounds, v, dv, out var firstV, continueOuter))
            return false;
        if (secondPartials && (!TryReadSecondBasis(knotsU, spanU, uBounds, ddu) ||
                               !TryReadSecondBasis(knotsV, spanV, vBounds, ddv)))
            return false;

        var countV = knotsV.Length - degreeV - 1;
        var origin = homogeneous.IsEmpty ? new RoundedVector3d(points[firstU * countV + firstV]) : default;
        var rational = !homogeneous.IsEmpty || !weights.IsEmpty;
        var point = default(RoundedSplineControl);
        var partialU = default(RoundedSplineControl);
        var partialV = default(RoundedSplineControl);
        var partialUU = default(RoundedSplineControl);
        var partialUV = default(RoundedSplineControl);
        var partialVV = default(RoundedSplineControl);
        for (var i = 0; i < u.Length; i++)
        for (var j = 0; j < v.Length; j++)
        {
            var index = (firstU + i) * countV + firstV + j;
            var control = ReadControl(points, weights, homogeneous, index, origin);
            point = Accumulate(point, control, u[i] * v[j]);
            if (firstPartials)
            {
                partialU = Accumulate(partialU, control, du[i] * v[j]);
                partialV = Accumulate(partialV, control, u[i] * dv[j]);
            }
            if (secondPartials)
            {
                partialUU = Accumulate(partialUU, control, ddu[i] * v[j]);
                partialUV = Accumulate(partialUV, control, du[i] * dv[j]);
                partialVV = Accumulate(partialVV, control, u[i] * ddv[j]);
            }
        }
        if (rational && !(point.Weight.IsFinite && (point.Weight.Low > 0 || allowSignedWeights && point.Weight.High < 0)))
            return false;
        jet = new(point, partialU, partialV, origin, rational, partialUU, partialUV, partialVV);
        return true;

        static RoundedSplineControl Accumulate(RoundedSplineControl a, RoundedSplineControl b, RoundedInterval factor) =>
            RoundedSplineControl.Add(a, RoundedSplineControl.Scale(b, factor));
    }

    private static bool TryReadBasis(ReadOnlySpan<double> knots, double parameter, Span<RoundedInterval> basis,
        Span<RoundedInterval> derivatives, out int first) =>
        TryReadBasis(knots, SplineBasis.FindSpan(knots, basis.Length - 1, parameter, Left), parameter, basis, derivatives, out first);

    private static bool TryReadBasis(ReadOnlySpan<double> knots, int span, RoundedInterval parameter, Span<RoundedInterval> basis,
        Span<RoundedInterval> derivatives, out int first, bool continueOuter = false)
    {
        first = 0;
        var degree = basis.Length - 1;
        if (!(knots[span] < knots[span + 1]) ||
            !continueOuter && (parameter.Low < knots[span] || parameter.High > knots[span + 1]))
            return false;
        first = span - degree;
        basis[0] = 1;
        for (var order = 1; order <= degree; order++)
        {
            if (order == degree && !derivatives.IsEmpty)
            {
                // Differentiate the degree-minus-one basis before the final expansion.
                for (var i = 0; i < degree; i++)
                {
                    var width = Difference(knots[span + i + 1], knots[first + i + 1]);
                    if (!(width.Low > 0 && double.IsFinite(width.High)))
                        return false;
                    var value = basis[i] * degree / width;
                    derivatives[i] -= value;
                    derivatives[i + 1] += value;
                }
            }
            var saved = default(RoundedInterval);
            for (var i = 0; i < order; i++)
            {
                var low = knots[span + 1 + i - order];
                var high = knots[span + 1 + i];
                var width = Difference(high, low);
                if (!(width.Low > 0 && double.IsFinite(width.High)))
                    return false;
                var term = basis[i] / width;
                basis[i] = saved + Difference(high, parameter) * term;
                saved = Difference(parameter, low) * term;
            }
            basis[order] = saved;
        }
        return true;

        static RoundedInterval Difference(RoundedInterval a, RoundedInterval b) =>
            a.Low == a.High && a == b ? default : a - b;
    }

    private static RoundedVector3d ReadVector(RoundedSplineControl control) => new(control.X, control.Y, control.Z);

    private readonly record struct NetJet(RoundedSplineControl Point, RoundedSplineControl U, RoundedSplineControl V,
        RoundedVector3d Origin, bool Rational, RoundedSplineControl UU, RoundedSplineControl UV, RoundedSplineControl VV)
    {
        // The omitted W^2 denominator is positive and cannot change the normal direction.
        internal RoundedVector3d Tangent(RoundedSplineControl partial) =>
            Rational ? ReadVector(partial) * Point.Weight - ReadVector(Point) * partial.Weight : ReadVector(partial);
    }
}
