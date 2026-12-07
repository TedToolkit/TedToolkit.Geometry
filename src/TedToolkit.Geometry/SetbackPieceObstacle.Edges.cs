// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the positive-weight spline spans in SolidCore's blend/blend_corner/on_face.rs.

using System.Diagnostics.CodeAnalysis;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal sealed partial record SetbackPieceObstacle
{
    internal static bool TryCreate(BrepEdge edge, double gap, [NotNullWhen(true)] out SetbackPieceObstacle? obstacle)
    {
        obstacle = null;
        if (!(edge.Interval.Length > 0 && double.IsFinite(edge.Interval.Length) && gap >= 0 && double.IsFinite(gap)))
            return false;

        switch (edge.Curve)
        {
            case HomogeneousBSplineCurve curve:
                return Finish(Extract(SetbackBoundaryClearance.Enclose(curve.ControlPoints), curve.Knots, curve.Degree, edge.Interval),
                    gap, out obstacle);
            case BSplineCurve spline:
                return FromSpline(spline, edge.Interval, gap, out obstacle);
            case LineSegment3d segment:
                return FromSpline(segment.ToBSplineCurve(), edge.Interval, gap, out obstacle);
            case Line3d line:
                return Finish([[OnLine(line, edge.Interval.Min), OnLine(line, edge.Interval.Max)]], gap, out obstacle);
            case CircularArc3d arc:
                if (edge.Interval.Min < arc.StartAngleRadians || edge.Interval.Max > arc.EndAngleRadians)
                    return false;
                return FromCircle(arc.Circle, edge.Interval, gap, out obstacle);
            case Circle3d circle:
                return FromCircle(circle, edge.Interval, gap, out obstacle);
            default:
                return false;
        }
    }

    private static bool FromCircle(Circle3d circle, ParameterInterval angles, double gap, [NotNullWhen(true)] out SetbackPieceObstacle? obstacle)
    {
        obstacle = null;
        if (!(angles.Length <= Math.Tau))
            return false;
        var form = new CircularArc3d(circle, angles.Min, angles.Max).ToBSplineCurve();
        var scale = circle.Frame.Origin.MaximumMagnitude + circle.Radius;
        var conversionError = (Interval)Math.ScaleB(1, -44) * scale;
        return FromSpline(form, new(form.DomainStart, form.DomainEnd), ((Interval)gap + conversionError).High, out obstacle);
    }

    private static RoundedSplineControl OnLine(Line3d line, double parameter) =>
        new((Interval)line.Origin.X + (Interval)line.Direction.X * parameter,
            (Interval)line.Origin.Y + (Interval)line.Direction.Y * parameter,
            (Interval)line.Origin.Z + (Interval)line.Direction.Z * parameter, 1);

    private static bool FromSpline(BSplineCurve curve, ParameterInterval domain, double gap, [NotNullWhen(true)] out SetbackPieceObstacle? obstacle)
    {
        var data = new RoundedSplineControl[curve.ControlPoints.Length];
        for (var i = 0; i < data.Length; i++)
        {
            var point = curve.ControlPoints[i];
            Interval w = curve.Weights.IsEmpty ? 1 : curve.Weights[i];
            data[i] = new((Interval)point.X * w, (Interval)point.Y * w, (Interval)point.Z * w, w);
        }
        return Finish(Extract(data, curve.Knots, curve.Degree, domain), gap, out obstacle);
    }

    private static RoundedSplineControl[][] Extract(RoundedSplineControl[] data, ReadOnlySpan<double> knots, int degree,
        ParameterInterval domain)
    {
        if (domain.Min < knots[degree] || domain.Max > knots[data.Length])
            return [];
        var spans = new List<RoundedSplineControl[]>();
        for (var i = degree; i < data.Length; i++)
        {
            var a = Math.Max(domain.Min, knots[i]);
            var b = Math.Min(domain.Max, knots[i + 1]);
            if (!(b > a))
                continue;
            var first = i - degree;
            var local = data.AsSpan(first, degree + 1).ToArray();
            spans.Add(BSplineSurface.ExtractAxis(local, local.Length, 1, first, knots, a, b, alongU: true));
        }
        return spans.ToArray();
    }

    private static bool Finish(RoundedSplineControl[][] pieces, double gap, [NotNullWhen(true)] out SetbackPieceObstacle? obstacle)
    {
        obstacle = null;
        if (pieces.Length == 0)
            return false;
        var witnesses = new Point3d[pieces.Length];
        var error = 0d;
        for (var i = 0; i < pieces.Length; i++)
        {
            if (!SetbackBoundaryClearance.TryProject(pieces[i][..1], out var ends, out _))
                return false;
            var p = ends[0];
            witnesses[i] = p.Midpoint.AsPoint();
            error = Math.Max(error, ((Interval)(p.X.High - p.X.Low) + (p.Y.High - p.Y.Low) + (p.Z.High - p.Z.Low)).High);
        }
        var bound = ((Interval)gap + error).High;
        if (!double.IsFinite(bound))
            return false;
        obstacle = new(pieces, bound, witnesses);
        return true;
    }
}
