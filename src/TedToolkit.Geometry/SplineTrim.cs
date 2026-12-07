// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts trim_with_zone_tol and knot_within_pole in nurbs/b_spline_curve_n_lib.rs.

namespace TedToolkit.Geometry;

internal static class SplineTrim
{
    internal const double DefaultZoneTolerance = 1e-5;
    private const double PoleTolerance = DefaultZoneTolerance / 10;

    internal static void ValidateTolerance(double zoneTolerance)
    {
        if (!(zoneTolerance >= 0 && double.IsFinite(zoneTolerance)))
            throw new ArgumentOutOfRangeException(nameof(zoneTolerance));
    }

    internal static TrimRange Resolve(ICurve3d curve, ReadOnlySpan<double> knots, int degree,
        ParameterInterval interval, double zoneTolerance, bool rationalModel)
    {
        ValidateTolerance(zoneTolerance);
        if (!(interval.Length > 0 && double.IsFinite(interval.Length)))
            throw new ArgumentOutOfRangeException(nameof(interval));
        var domain = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        var start = interval.Min;
        var end = interval.Max;
        const double zero = Line3d.EffectiveZero;
        if (start <= domain.Min + zero && end >= domain.Max - zero)
            return new(domain, 0, 0);

        var startEpsilon = 100 * (zero * (1 + Math.Abs(start)));
        var endEpsilon = 100 * (zero * (1 + Math.Abs(end)));
        if (!domain.Contains(start) && !(Math.Abs(start - domain.Min) < startEpsilon) ||
            !domain.Contains(end) && !(Math.Abs(end - domain.Max) < endEpsilon))
            throw new ArgumentOutOfRangeException(nameof(interval), "A trim endpoint lies outside the active domain.");
        var startZone = ParameterTolerance(curve, domain, domain.Clamp(start), zoneTolerance);
        var endZone = ParameterTolerance(curve, domain, domain.Clamp(end), zoneTolerance);
        start = domain.Clamp(start);
        end = domain.Clamp(end);
        // The lower end can advance through neighboring close knots. The upper end takes the first match.
        foreach (var knot in knots)
        {
            if (knot < domain.Min)
                continue;
            if (knot > domain.Max || knot > end + endEpsilon)
                break;
            if (Math.Abs(knot - start) < startEpsilon)
                start = knot;
            if (Math.Abs(knot - end) < endEpsilon)
            {
                end = knot;
                break;
            }
        }
        if (end - start < startEpsilon + endEpsilon)
        {
            // Use the original in-domain limits if snapping would lose the retained span.
            start = domain.Clamp(interval.Min);
            end = domain.Clamp(interval.Max);
            if (end - start < zero)
                throw new ArgumentOutOfRangeException(nameof(interval), "The trim endpoints are too close.");
        }

        if (rationalModel)
        {
            var atStart = SnapPole(curve, knots, degree, start, startZone, zoneTolerance);
            var atEnd = SnapPole(curve, knots, degree, end, endZone, zoneTolerance);
            if (atEnd - atStart > startEpsilon + endEpsilon)
                (start, end) = (atStart, atEnd);
        }
        if (Math.Abs(start - domain.Min) < startEpsilon && Math.Abs(end - domain.Max) < endEpsilon)
            return new(domain, 0, 0);
        return new(new(start, end), startZone, endZone);
    }

    internal static bool NeedsCleanup(ICurve3d curve, ReadOnlySpan<double> knots, int degree,
        TrimRange trim, bool rational, bool preservePlanarSpans)
    {
        var head = knots[degree + 1];
        var tail = knots[^(degree + 2)];
        if (!(trim.Interval.Min < head && head < trim.Interval.Max))
            return false;
        var shortHead = head - trim.Interval.Min < trim.StartZone;
        var shortTail = trim.Interval.Max - tail < trim.EndZone;
        if (!shortHead && !shortTail)
            return false;
        if (!rational && !preservePlanarSpans)
            return true;
        return shortHead && IsPole(curve, new(trim.Interval.Min, head)) ||
            shortTail && IsPole(curve, new(tail, trim.Interval.Max));
    }

    private static double ParameterTolerance(ICurve3d curve, ParameterInterval domain, double parameter, double zone)
    {
        if (zone == 0)
            return 0;
        try
        {
            var speed = curve switch
            {
                BSplineCurve spline => spline.EvaluateWithDerivative(parameter, SplineKnotSide.Left).Derivative.Length,
                HomogeneousBSplineCurve spline => spline.EvaluateWithDerivative(parameter, SplineKnotSide.Left).Derivative.Length,
                _ => curve.EvaluateJet(parameter, SplineKnotSide.Left).FirstDerivative.Length,
            };
            return speed < Line3d.EffectiveZero ? domain.Length / 100 : zone / speed;
        }
        catch (ArithmeticException)
        {
            // An undefined Cartesian derivative cannot justify moving a homogeneous cut.
            return 0;
        }
    }

    private static double SnapPole(ICurve3d curve, ReadOnlySpan<double> knots, int degree,
        double parameter, double parameterTolerance, double zone)
    {
        if (parameterTolerance <= 0 || parameter <= curve.DomainStart || parameter >= curve.DomainEnd)
            return parameter;
        var span = SplineBasis.FindSpan(knots, degree, parameter);
        var lo = knots[span];
        var hi = knots[span + 1];
        if (lo == parameter)
            return parameter;
        if (hi - parameter < parameter - lo)
            (lo, hi) = (hi, lo);

        foreach (var knot in (ReadOnlySpan<double>)[lo, hi])
        {
            if (!(curve.DomainStart < knot && knot < curve.DomainEnd &&
                  Math.Abs(knot - parameter) < parameterTolerance) ||
                SplineBasis.ReadKnotMultiplicity(knots, knot) > degree)
                continue;
            if (IsPole(curve, new(knot, parameter)))
                return IsPointSized(curve, zone) ? parameter : knot;
        }
        return parameter;
    }

    private static bool IsPole(ICurve3d curve, ParameterInterval interval) => curve switch
    {
        BSplineCurve spline => WithinPole(spline.Extract(interval).ControlPoints),
        HomogeneousBSplineCurve spline =>
            ReadCartesianControls(spline.Extract(interval).ControlPoints) is { } points && WithinPole(points),
        _ => false,
    };

    private static bool WithinPole(ReadOnlySpan<Point3d> points)
    {
        foreach (var point in points[1..])
            if (point.OffsetFrom(points[0]).Length > PoleTolerance)
                return false;
        return true;
    }

    private static bool IsPointSized(ICurve3d curve, double zone)
    {
        ReadOnlySpan<Point3d> controls;
        if (curve is BSplineCurve cartesian)
            controls = cartesian.ControlPoints;
        else if (curve is HomogeneousBSplineCurve homogeneous &&
                 ReadCartesianControls(homogeneous.ControlPoints) is { } points)
            controls = points;
        else
            return true;
        var bounds = new Bounds3d(controls[0]);
        foreach (var point in controls[1..])
            bounds = bounds.Include(point);
        return bounds.MaximumLength <= Math.Max(zone, Line3d.EffectiveZero * (1 + bounds.MaximumMagnitude));
    }

    private static Point3d[]? ReadCartesianControls(ReadOnlySpan<HomogeneousPoint3d> controls)
    {
        var points = new Point3d[controls.Length];
        var positive = controls[0].Weight > 0;
        for (var i = 0; i < points.Length; i++)
            if ((controls[i].Weight > 0) != positive || !controls[i].TryGetCartesianPoint(out points[i]))
                return null;
        return points;
    }

    internal readonly record struct TrimRange(ParameterInterval Interval, double StartZone, double EndZone);
}
