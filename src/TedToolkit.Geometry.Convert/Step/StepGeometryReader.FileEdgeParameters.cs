// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts edge_params in step-export/src/map.rs and bspline_param in step-export/src/geom.rs.

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private static (double Start, double End) FileEdgeParameters(ulong id, ICurve3d curve, Point3d start, Point3d end,
        bool closed, bool sameSense)
    {
        switch (curve)
        {
            case Line3d line:
                if (closed)
                    throw new StepGeometryException(id, "A STEP line edge cannot be closed.");
                var unit = FileUnit(id, line.Direction);
                var speed = line.Direction.Length;
                return (start.OffsetFrom(line.Origin).Dot(unit) / speed, end.OffsetFrom(line.Origin).Dot(unit) / speed);
            case Circle3d circle:
                return FileConicParameters(circle.Frame, circle.Radius, circle.Radius, start, end, closed, sameSense);
            case Ellipse3d ellipse:
                return FileConicParameters(ellipse.Frame, ellipse.XRadius, ellipse.YRadius, start, end, closed, sameSense);
            case BSplineCurve spline:
                if (closed)
                    return sameSense ? (spline.DomainStart, spline.DomainEnd) : (spline.DomainEnd, spline.DomainStart);
                return (FileSplineParameter(spline, start), FileSplineParameter(spline, end));
        }
        throw new NotSupportedException($"STEP edge #{id} has no supported file curve parameterization.");
    }

    private static (double Start, double End) FileConicParameters(Frame3d frame, double xRadius, double yRadius, Point3d start,
        Point3d end, bool closed, bool sameSense)
    {
        var first = Angle(start);
        var last = Angle(end);
        var sign = sameSense ? 1 : -1;
        var span = closed ? Math.Tau : PeriodicParameterMath.PositiveRemainder(sign * (last - first), Math.Tau);
        last = first + sign * (span == 0 ? Math.Tau : span);
        if (Math.Max(first, last) > Math.Tau)
            return (first - Math.Tau, last - Math.Tau);
        if (Math.Min(first, last) < -Math.Tau)
            return (first + Math.Tau, last + Math.Tau);
        return (first, last);

        double Angle(Point3d point)
        {
            var local = frame.ToLocal(point);
            return Math.Atan2(local.Y / yRadius, local.X / xRadius);
        }
    }

    private static double FileSplineParameter(BSplineCurve spline, Point3d point)
    {
        var distinct = 1;
        var knots = spline.Knots;
        for (var i = 1; i < knots.Length; i++)
            if (knots[i] != knots[i - 1])
                distinct++;
        var samples = Math.Min(Math.Max(distinct, 2) * 16, 4096);
        var lo = spline.DomainStart;
        var hi = spline.DomainEnd;
        var step = (hi - lo) / samples;
        var best = lo;
        var distance = double.PositiveInfinity;
        for (var i = 0; i <= samples; i++)
        {
            var parameter = i == samples ? hi : lo + i * step;
            var candidate = Distance(parameter);
            if (candidate < distance)
            {
                distance = candidate;
                best = parameter;
            }
        }
        var a = Math.Max(lo, best - step);
        var b = Math.Min(hi, best + step);
        for (var i = 0; i < 100; i++)
        {
            var m1 = a + (b - a) / 3;
            var m2 = b - (b - a) / 3;
            if (Distance(m1) < Distance(m2))
                b = m2;
            else
                a = m1;
        }
        var t = (a + b) * .5;
        var refined = Distance(t);
        if (Distance(lo) <= refined)
            return lo;
        return Distance(hi) <= refined ? hi : t;

        double Distance(double parameter) => spline.Evaluate(parameter).OffsetFrom(point).Length;
    }
}
