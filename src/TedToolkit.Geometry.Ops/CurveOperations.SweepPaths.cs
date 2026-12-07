// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts Curve::from_record in solidcore-ops/src/sweep/record.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class CurveOperations
{
    /// <summary>Creates the exact sweep curves described by a portable curve and a parameter interval.</summary>
    /// <param name="curve">A spatial segment, polyline, conic, or positive-weight spline record.</param>
    /// <param name="start">The finite lower parameter of the requested interval.</param>
    /// <param name="end">The finite upper parameter of the requested interval.</param>
    /// <returns>Analytic line segments or a circular arc, or one clamped spline for an ellipse or spline record.</returns>
    /// <remarks>A segment's parameters may be extrapolated. A polyline is cut at its integer corner parameters.
    /// Output line segments use [0, 1] individually. Circles retain their angles and splines retain their active
    /// parameterization over the extracted interval. Ellipses use a rational spline on the turned interval in radian units.</remarks>
    /// <exception cref="ArgumentNullException">The record is null.</exception>
    /// <exception cref="ArgumentException">The interval, record, or sweep curve type is invalid.</exception>
    /// <exception cref="ArithmeticException">An exact curve could not be represented in the finite coordinate range.</exception>
    public static ICurve3d[] CreateSweepCurves(CurveRecord curve, double start, double end)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (!(double.IsFinite(start) && double.IsFinite(end) && start < end))
            throw new ArgumentException("A sweep interval must be finite and increasing.");

        if (curve is CircleRecord circle)
            return CurveConverter.TryToCircularArc(circle, start, end, out var arc) ? [arc]
                : throw new ArgumentException("The source circle cannot be represented by a sweep arc.", nameof(curve));
        if (curve is EllipseRecord ellipse)
            return [CurveConverter.ToEllipticalSweepSpline(ellipse, start, end)];
        if (curve is not (SegmentRecord or PolylineRecord or SplineCurveRecord or HomogeneousSplineCurveRecord))
            throw new ArgumentException("The record does not describe an exact spatial sweep curve.", nameof(curve));

        return CurveConverter.ToKernel(curve) switch
        {
            LineSegment3d line when line.Start != line.End => [CreateSweepLine(line.Evaluate(start), line.Evaluate(end))],
            LineSegment3d => throw new ArgumentException("A line record needs distinct source endpoints.", nameof(curve)),
            Polyline3d polyline => CutSweepPolyline(polyline, start, end),
            BSplineCurve spline => [spline.Extract(GetSweepSplineInterval(spline.Knots, spline.DomainStart, spline.DomainEnd, start, end))],
            HomogeneousBSplineCurve spline => [CutSweepHomogeneous(spline, start, end)],
            _ => throw new ArgumentException("The record does not describe an exact spatial sweep curve.", nameof(curve)),
        };
    }

    private static ICurve3d[] CutSweepPolyline(Polyline3d polyline, double start, double end)
    {
        if (!(start >= 0 && end <= polyline.DomainEnd))
            throw new ArgumentException("A polyline sweep interval must be inside the polyline's domain.");
        var first = (int)Math.Floor(start);
        var stop = (int)Math.Ceiling(end);
        var segments = new ICurve3d[stop - first];
        for (var i = first; i < stop; i++)
            segments[i - first] = CreateSweepLine(polyline.Evaluate(Math.Max(i, start)), polyline.Evaluate(Math.Min(i + 1, end)));
        return segments;
    }

    private static HomogeneousBSplineCurve CutSweepHomogeneous(HomogeneousBSplineCurve spline, double start, double end)
    {
        if (spline.Degree == 0)
            throw new ArgumentException("A sweep spline needs a positive degree.", nameof(spline));
        foreach (var control in spline.ControlPoints)
            if (!(control.Weight > 0))
                throw new ArgumentException("A sweep spline requires positive homogeneous weights.", nameof(spline));
        return spline.Extract(GetSweepSplineInterval(spline.Knots, spline.DomainStart, spline.DomainEnd, start, end));
    }

    private static ParameterInterval GetSweepSplineInterval(ReadOnlySpan<double> knots, double domainStart, double domainEnd,
        double start, double end)
    {
        const double parameterZero = 1e-12;
        if (start - parameterZero <= domainStart && end + parameterZero >= domainEnd)
            return new(domainStart, domainEnd);

        var startTolerance = 100 * (parameterZero * (1 + Math.Abs(start)));
        var endTolerance = 100 * (parameterZero * (1 + Math.Abs(end)));
        if (domainStart - start >= startTolerance || end - domainEnd >= endTolerance || start >= domainEnd || end <= domainStart)
            throw new ArgumentException("A spline sweep interval cannot cut outside its active domain.");

        var lower = Math.Max(start, domainStart);
        var upper = Math.Min(end, domainEnd);
        foreach (var knot in knots)
        {
            if (knot < domainStart)
                continue;
            if (knot > domainEnd)
                break;
            if (Math.Abs(knot - lower) < startTolerance)
                lower = knot;
            if (Math.Abs(knot - upper) < endTolerance)
            {
                upper = knot;
                break;
            }
            if (knot > upper + endTolerance)
                break;
        }
        if (Math.Abs(upper - lower) < startTolerance + endTolerance)
        {
            (lower, upper) = (start, end);
            if (upper - lower < parameterZero)
                throw new ArgumentException("The spline sweep endpoints are numerically coincident.");
        }
        if (!(domainStart <= lower && lower < upper && upper <= domainEnd))
            throw new ArgumentException("The spline sweep interval is outside its active domain.");
        return new(lower, upper);
    }

    private static LineSegment3d CreateSweepLine(Point3d start, Point3d end)
    {
        if (!(double.IsFinite(start.X) && double.IsFinite(start.Y) && double.IsFinite(start.Z) &&
            double.IsFinite(end.X) && double.IsFinite(end.Y) && double.IsFinite(end.Z)))
            throw new ArithmeticException("The sweep line's endpoints are outside the finite coordinate range.");
        return new(start, end);
    }
}
