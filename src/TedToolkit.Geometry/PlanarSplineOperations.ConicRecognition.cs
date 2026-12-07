// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts circle_plane and the exact conic branches of SolidCore's curve/spline_projection.rs.

namespace TedToolkit.Geometry;

public static partial class PlanarSplineOperations
{
    private const double FullTurnRoundoff = 64 * Roundoff;

    private static (PlanarEllipseImage? Ellipse, CircularArc3d? Arc) ReadSplineConicEvidence(ExactCurveSplineForm form,
        BSplineCurve selected, ICurve3d? label, Frame3d target)
    {
        try
        {
            var ellipse = ReadLabelledEllipse(form, label, target);
            var arc = ellipse is null || label is Circle3d ? ReadCircularArc(selected) : null;
            if (ellipse is null && arc is { EndAngleRadians: Math.Tau } circle)
                ellipse = ProjectEllipse(circle.Circle.Frame, circle.Circle.Radius, circle.Circle.Radius, target);
            return (ellipse, arc);
        }
        catch (ArithmeticException)
        {
            return (null, null);
        }
    }

    private static PlanarEllipseImage? ReadLabelledEllipse(ExactCurveSplineForm form, ICurve3d? label, Frame3d target)
    {
        var definition = label switch
        {
            Circle3d circle => (circle.Frame, circle.Radius, circle.Radius),
            Ellipse3d ellipse => (ellipse.Frame, ellipse.XRadius, ellipse.YRadius),
            _ => (Frame3d.Identity, 0, 0),
        };
        var (frame, x, y) = definition;
        var spline = form.Spline;
        if (!(x > 0 && y > 0 && frame.IsValid() && frame.Origin.IsFinite && spline.IsClamped) ||
            form.Domain.Min != spline.DomainStart || form.Domain.Max != spline.DomainEnd ||
            spline.ControlPoints[0] != spline.ControlPoints[^1])
            return null;
        return HomogeneousBSplineCurve.TryMeasureConicSweep(spline, frame, x, y, out var sweep) &&
            Math.Abs(sweep - Math.Tau) <= FullTurnRoundoff
            ? ProjectEllipse(frame, x, y, target) : null;
    }

    private static CircularArc3d? ReadCircularArc(BSplineCurve spline)
    {
        if (spline.Degree is < 2 or > 9 || spline.Weights.IsEmpty)
            return null;

        const int stationCount = 17;
        Span<Point3d> stations = stackalloc Point3d[stationCount];
        var interval = new ParameterInterval(spline.DomainStart, spline.DomainEnd);
        for (var i = 0; i < stations.Length; i++)
            stations[i] = spline.Evaluate(interval.Evaluate(i / (stationCount - 1d)));

        var first = stations[0];
        var last = stations[^1];
        var closed = last.OffsetFrom(first).Length <= 1e-9 * Math.Max(1, first.OffsetFrom(default).Length);
        var second = stations[closed ? stationCount / 3 : stationCount / 2];
        var third = closed ? stations[2 * stationCount / 3] : last;
        if (!Circle3d.TryCreateThroughPoints(first, second, third, out var circle) || !(circle.Radius > 1e-9))
            return null;

        // Samples only propose a circle. Test the quadric and angular velocity of every retained span.
        var normal = circle.Frame.ZAxis;
        var check = 1e-7 * Math.Max(1, circle.Radius);
        foreach (var station in stations)
        {
            var offset = station.OffsetFrom(circle.Center);
            if (!(Math.Abs(offset.Length - circle.Radius) < check && Math.Abs(offset.Dot(normal)) < check))
                return null;
        }
        if (!HomogeneousBSplineCurve.TryMeasureConicSweep(spline, circle.Frame, circle.Radius, circle.Radius, out var sweep))
            return null;
        if (Math.Abs(sweep - Math.Tau) <= FullTurnRoundoff)
            sweep = Math.Tau;
        return sweep <= Math.Tau ? new(circle, 0, sweep) : null;
    }
}
