// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cross-operand edge contacts in boolean/topology_intersector and curve/curve/p8.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct PiecewiseWireContacts((double First, double Second)[] Points,
        (ParameterInterval First, ParameterInterval Second)[] Overlaps);

    private readonly record struct PiecewiseWireConic(Ellipse3d Ellipse, double Offset, double Scale)
    {
        public ParameterInterval Angles(ParameterInterval range) => new(Angle(range.Min), Angle(range.Max));
        private double Angle(double parameter) => Offset + Scale * parameter;
        public double Station(double angle, ParameterInterval range) => range.Clamp((angle - Offset) / Scale);
    }

    private static PiecewiseWireContacts IntersectPiecewiseWires(BrepEdge first, BrepEdge second, double zone)
    {
        if (ReferenceEquals(first.Curve, second.Curve) && first.Interval == second.Interval)
            return new([], [(first.Interval, second.Interval)]);
        var left = ReadPiecewiseWireConic(first.Curve);
        var right = ReadPiecewiseWireConic(second.Curve);
        if (left is { } a && right is { } b && ReadCoincidentConicWires(first, second, a, b, zone) is { } match)
            return match;
        if (left is { } conic && second.Curve is Line3d or LineSegment3d)
            return new(IntersectConicAndLine(first, second, conic.Ellipse, zone), []);
        if (right is { } other && first.Curve is Line3d or LineSegment3d)
            return new(IntersectConicAndLine(second, first, other.Ellipse, zone)
                .Select(pair => (pair.Line, pair.Conic)).ToArray(), []);

        var (firstGuide, _) = ReadPiecewiseWireSpline(first);
        var (secondGuide, _) = ReadPiecewiseWireSpline(second);
        if (ReferenceEquals(firstGuide, secondGuide))
            secondGuide = BSplineCurve.FromControlNet(secondGuide.Degree, secondGuide.ControlPoints, secondGuide.Knots, secondGuide.Weights);
        var hits = firstGuide.IntersectCurve(secondGuide, zone);
        var runs = BSplineCurve.JoinContinuousOverlaps(hits.LinearOverlaps.Concat(hits.CurvedOverlaps), firstGuide, secondGuide);
        return new(hits.Points.Select(hit => (MapFirst(hit.FirstParameter), MapSecond(hit.SecondParameter))).ToArray(),
            runs.Select(hit => (new ParameterInterval(MapFirst(hit.FirstParameters.Min), MapFirst(hit.FirstParameters.Max)),
                new ParameterInterval(MapSecond(hit.SecondStartParameter), MapSecond(hit.SecondEndParameter)))).ToArray());

        double MapFirst(double parameter) => MapPiecewiseWireParameter(first, firstGuide, left, parameter);
        double MapSecond(double parameter) => MapPiecewiseWireParameter(second, secondGuide, right, parameter);
    }

    private static (double Conic, double Line)[] IntersectConicAndLine(BrepEdge conic, BrepEdge line, Ellipse3d ellipse, double zone)
    {
        var start = line.Curve.Evaluate(line.Interval.Min);
        var end = line.Curve.Evaluate(line.Interval.Max, SplineKnotSide.Left);
        var support = new Line3d(start, end.OffsetFrom(start));
        var normal = ellipse.Frame.ZAxis;
        var before = start.OffsetFrom(ellipse.Center).Dot(normal);
        var after = end.OffsetFrom(ellipse.Center).Dot(normal);
        Span<double> parameters = stackalloc double[2];
        int count;
        if (Math.Abs(before) <= zone && Math.Abs(after) <= zone)
        {
            if (!ellipse.TryIntersectProjectedLine(support, parameters, out count, zone))
                return [];
        }
        else if (Math.Min(before, after) <= zone && Math.Max(before, after) >= -zone && before != after)
        {
            parameters[0] = before / (before - after);
            count = 1;
        }
        else
            return [];

        var points = new List<(double, double)>();
        var margin = zone / support.Direction.Length;
        for (var i = 0; i < count; i++)
        {
            var fraction = parameters[i];
            if (!(fraction >= -margin && fraction <= 1 + margin))
                continue;
            fraction = Math.Clamp(fraction, 0, 1);
            var search = new CurvePointSearchOptions(CurvePointQuery.Intersect, zone);
            foreach (var hit in BrepCurveGeometry.SolvePoint(conic, support.Evaluate(fraction), search))
                points.Add((hit.Parameters.Min, line.Interval.Evaluate(fraction)));
        }
        return points.ToArray();
    }

    private static PiecewiseWireContacts? ReadCoincidentConicWires(BrepEdge first, BrepEdge second,
        PiecewiseWireConic a, PiecewiseWireConic b, double zone)
    {
        var left = a.Ellipse;
        var right = b.Ellipse;
        var centerGap = left.Center.OffsetFrom(right.Center).Length;
        if (centerGap > zone / 4)
            return null;
        var axis = right.Frame.XAxis.Scale(right.XRadius);
        var phase = Math.Atan2(axis.Dot(left.Frame.YAxis) / left.YRadius, axis.Dot(left.Frame.XAxis) / left.XRadius);
        var sign = Math.CopySign(1, left.Frame.ZAxis.Dot(right.Frame.ZAxis));
        var (sin, cos) = Math.SinCos(phase);
        var x = left.Frame.XAxis.Scale(cos * left.XRadius).Add(left.Frame.YAxis.Scale(sin * left.YRadius));
        var y = left.Frame.XAxis.Scale(-sign * sin * left.XRadius).Add(left.Frame.YAxis.Scale(sign * cos * left.YRadius));
        if (centerGap + axis.Subtract(x).Length + right.Frame.YAxis.Scale(right.YRadius).Subtract(y).Length > zone / 4)
            return null;

        var range = a.Angles(first.Interval);
        var other = b.Angles(second.Interval).Scale(sign).Translate(phase);
        var middleTurn = Math.Round((range.Midpoint - other.Midpoint) / Math.Tau);
        var points = new List<(double, double)>();
        var overlaps = new List<(ParameterInterval, ParameterInterval)>();
        for (var i = -1; i <= 1; i++)
        {
            var shift = (middleTurn + i) * Math.Tau;
            if (!range.TryIntersect(other.Translate(shift), out var common))
                continue;
            var from = a.Station(common.Min, first.Interval);
            var to = a.Station(common.Max, first.Interval);
            var otherFrom = b.Station(sign * (common.Min - shift - phase), second.Interval);
            var otherTo = b.Station(sign * (common.Max - shift - phase), second.Interval);
            if (from == to || otherFrom == otherTo)
                points.Add((from, otherFrom));
            else
                overlaps.Add((new(from, to), new(otherFrom, otherTo)));
        }
        return new(points.ToArray(), overlaps.ToArray());
    }

    private static (BSplineCurve Spline, PiecewiseWireConic? Conic) ReadPiecewiseWireSpline(BrepEdge edge)
    {
        if (BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is { } affine)
            return (affine.Reparameterize(edge.Interval), null);
        if (ReadPiecewiseWireConic(edge.Curve) is { } conic)
        {
            var angular = conic.Angles(edge.Interval);
            var (form, range) = ConicSplineForm.Create(conic.Ellipse, angular.Min, angular.Max);
            if (form.Extract(range).TryToBSplineCurve(out var spline))
                return (spline, conic);
        }
        if (edge.Curve is Hyperbola3d hyperbola)
            return (hyperbola.WithDomain(edge.Interval).ToBSplineCurve(), null);
        throw new NotSupportedException("Wire imprint needs a bounded spline or a supported conic.");
    }

    private static double MapPiecewiseWireParameter(BrepEdge edge, ICurve3d guide, PiecewiseWireConic? conic,
        double parameter)
    {
        if (conic is { } angular)
            return angular.Station(ConicSplineForm.AngleAtParameter(parameter), edge.Interval);
        if (edge.Curve is Hyperbola3d hyperbola)
        {
            if (parameter == guide.DomainStart || parameter == guide.DomainEnd)
                return parameter;
            return edge.Interval.Clamp(hyperbola.GetParameterCandidate(guide.Evaluate(parameter)));
        }
        return edge.Interval.Clamp(parameter);
    }

    private static PiecewiseWireConic? ReadPiecewiseWireConic(ICurve3d curve) => curve switch
    {
        Circle3d circle when circle.Radius > 0 => new(new(circle.Frame, circle.Radius, circle.Radius), 0, 1),
        CircularArc3d arc when arc.Circle.Radius > 0 => new(new(arc.Circle.Frame, arc.Circle.Radius, arc.Circle.Radius), 0, 1),
        Ellipse3d ellipse => new(ellipse, 0, 1),
        EllipticalArc3d arc when arc.SweepRadians != 0 => new(arc.Ellipse, arc.StartAngleRadians, arc.SweepRadians),
        _ => null,
    };
}
