// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's eval/plan.rs and eval/plan/normal.rs.

namespace TedToolkit.Geometry;

public sealed partial class SurfaceEvaluationPlan
{
    private const double MinimumNormalSineSquared = 1e-20;
    private static readonly double CollapsedBoundaryRoundoff = 64 * (double.BitIncrement(1) - 1);

    /// <summary>Evaluates the point and its oriented unit normal from the first partials at regular parameters.</summary>
    /// <param name="parameters">A finite pair in the <see cref="Evaluator"/> chart.</param>
    /// <param name="point">The evaluated position on success, or the default value.</param>
    /// <param name="normal">The unit U × V normal, carried through any revolution placement, or zero on failure.</param>
    /// <returns>True for a finite point with independent tangents away from a collapsed boundary.</returns>
    public bool TryEvaluateRegularNormal(Point2d parameters, out Point3d point, out Vector3d normal)
    {
        point = default;
        normal = default;
        if (!TryReadPartials(parameters, out var sample) || IsCollapsedBoundary(parameters) ||
            !TryReadOrientedNormal(sample.DerivativeU, sample.DerivativeV, out normal))
            return false;
        point = sample.Point;
        return true;
    }

    /// <summary>Evaluates the point and its oriented unit normal, sampling just inside the domain at a pole.</summary>
    /// <param name="parameters">A finite pair in the <see cref="Evaluator"/> chart.</param>
    /// <param name="point">The position at the requested parameters on success, or the default value.</param>
    /// <param name="normal">The oriented unit normal at the point or at an interior sample, or zero on failure.</param>
    /// <returns>True when the requested point is finite and an oriented normal can be sampled.</returns>
    /// <remarks>A sampled pole normal follows one approach inside the active knot intervals. The surface can have different limits in other directions.</remarks>
    public bool TryEvaluateNormal(Point2d parameters, out Point3d point, out Vector3d normal)
    {
        point = default;
        normal = default;
        if (!TryReadPartials(parameters, out var sample))
            return false;
        if (!IsCollapsedBoundary(parameters) && TryReadOrientedNormal(sample.DerivativeU, sample.DerivativeV, out normal))
        {
            point = sample.Point;
            return true;
        }

        var center = Evaluator switch
        {
            PeriodicSplineSurface3d spline => spline.WrapParameters(parameters.X, parameters.Y),
            PlacedRevolutionSurface3d revolution => WrapProfile(revolution, parameters),
            _ => parameters,
        };
        var step = 1e-6 * (1 + Math.Max(Math.Abs(center.X), Math.Abs(center.Y)));
        var (rangeU, rangeV) = Evaluator switch
        {
            PeriodicSplineSurface3d spline => ((ParameterInterval?)spline.DomainU, (ParameterInterval?)spline.DomainV),
            PlacedRevolutionSurface3d { ProfileParameterFirst: true } revolution => (revolution.ProfileDomain, null),
            PlacedRevolutionSurface3d revolution => (null, revolution.ProfileDomain),
            _ => (null, null),
        };
        ReadOnlySpan<Vector2d> offsets = [new(1, 1), new(-1, 1), new(1, -1), new(-1, -1)];
        foreach (var direction in offsets)
        {
            var nearby = center.Along(direction, step);
            if (nearby == center || rangeU?.Contains(nearby.X) == false || rangeV?.Contains(nearby.Y) == false ||
                !TryReadPartials(nearby, out var interior, differentiateSplineControls: true) || IsCollapsedBoundary(nearby) ||
                !TryReadOrientedNormal(interior.DerivativeU, interior.DerivativeV, out normal))
                continue;
            point = sample.Point;
            return true;
        }
        return false;
    }

    private bool TryReadPartials(Point2d parameters, out (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) sample,
        bool differentiateSplineControls = false)
    {
        sample = default;
        if (!parameters.IsFinite)
            return false;
        try
        {
            // At a pole, differentiating the homogeneous control net avoids cancellation in a small tangent.
            sample = differentiateSplineControls && Evaluator is PeriodicSplineSurface3d spline
                ? spline.EvaluateFirstPartialsFromControlDifferences(parameters)
                : Evaluator.EvaluateWithDerivatives(parameters.X, parameters.Y);
            return sample.Point.IsFinite && sample.DerivativeU.IsFinite && sample.DerivativeV.IsFinite;
        }
        catch (Exception exception) when (exception is ArgumentOutOfRangeException or ArithmeticException)
        {
            return false;
        }
    }

    private bool TryReadOrientedNormal(Vector3d u, Vector3d v, out Vector3d normal)
    {
        normal = default;
        var cross = u.Cross(v);
        var squared = cross.LengthSquared;
        var scale = u.LengthSquared * v.LengthSquared;
        if (!double.IsNormal(scale) || !double.IsNormal(squared))
        {
            // Rescale individually when the relative-angle test exceeds the normal floating-point range.
            if (!u.TryNormalizeDirection(out var unitU) || !v.TryNormalizeDirection(out var unitV))
                return false;
            cross = unitU.Cross(unitV);
            squared = cross.LengthSquared;
            scale = 1;
        }
        if (!(squared > MinimumNormalSineSquared * scale) || !cross.TryNormalizeDirection(out normal))
            return false;
        if (_reversesNormal)
            normal = normal.Scale(-1);
        return true;
    }

    private static bool ReversesNormal(Transform3d placement)
    {
        var x = ScaledVector3d.From(placement.XAxis);
        var y = ScaledVector3d.From(placement.YAxis);
        var z = ScaledVector3d.From(placement.ZAxis);
        return x.Dot(y.Cross(z)).Significand < 0;
    }

    private static Point2d WrapProfile(PlacedRevolutionSurface3d revolution, Point2d parameters)
    {
        if (revolution.ProfilePeriod is null)
            return parameters;
        return revolution.ProfileParameterFirst
            ? new(PeriodicParameterMath.WrapInto(parameters.X, revolution.ProfileDomain), parameters.Y)
            : new(parameters.X, PeriodicParameterMath.WrapInto(parameters.Y, revolution.ProfileDomain));
    }

    private bool IsCollapsedBoundary(Point2d parameters)
    {
        if (Evaluator is not PeriodicSplineSurface3d spline)
            return false;
        var mapped = spline.WrapParameters(parameters.X, parameters.Y);
        var net = spline.Spline is BSplineSurface surface
            ? new CertifiedSplinePartials.Net(surface)
            : new CertifiedSplinePartials.Net((HomogeneousBSplineSurface)spline.Spline);
        return IsCollapsedBoundary(net, mapped.X, mapped.Y, fixedU: true) ||
            IsCollapsedBoundary(net, mapped.Y, mapped.X, fixedU: false);
    }

    private static bool IsCollapsedBoundary(CertifiedSplinePartials.Net net, double fixedParameter,
        double varyingParameter, bool fixedU)
    {
        var knots = fixedU ? net.KnotsU : net.KnotsV;
        var degree = fixedU ? net.DegreeU : net.DegreeV;
        var count = knots.Length - degree - 1;
        int row;
        int inward;
        if (fixedParameter == knots[degree] && knots[..(degree + 1)].IndexOfAnyExcept(fixedParameter) < 0)
        {
            row = 0;
            inward = 1;
        }
        else if (fixedParameter == knots[count] && knots[count..].IndexOfAnyExcept(fixedParameter) < 0)
        {
            row = count - 1;
            inward = row - 1;
        }
        else
            return false;

        var varyingDegree = fixedU ? net.DegreeV : net.DegreeU;
        var span = SplineBasis.FindSpan(fixedU ? net.KnotsV : net.KnotsU, varyingDegree, varyingParameter);
        var first = span - varyingDegree;
        if (!TryRead(net, fixedU, row, first, out var anchor))
            return false;

        // Compare only the active controls to the inward strip, in Cartesian coordinates.
        var scale = 0d;
        var deviation = 0d;
        for (var i = first; i <= span; i++)
        {
            if (!TryRead(net, fixedU, row, i, out var point) || !TryRead(net, fixedU, inward, i, out var neighbor))
                return false;
            deviation = Math.Max(deviation, point.OffsetFrom(anchor).MaximumMagnitude);
            scale = Math.Max(scale, neighbor.OffsetFrom(point).MaximumMagnitude);
        }
        return double.IsFinite(scale) && deviation <= CollapsedBoundaryRoundoff * scale;

        static bool TryRead(CertifiedSplinePartials.Net net, bool fixedU, int row, int index, out Point3d point) =>
            fixedU ? net.TryReadCartesian(row, index, out point) : net.TryReadCartesian(index, row, out point);
    }
}
