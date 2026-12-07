// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts continued_definition, hermite_seeds and feet_on in surface/extend/blend.rs.

namespace TedToolkit.Geometry;

internal static class BlendSpineContinuation
{
    internal static ProceduralBlendDefinition3d? Continue(ProceduralBlendDefinition3d definition, double station)
    {
        if (definition.Domain.U.Contains(station))
            return definition;
        var low = station < definition.Domain.U.Min;
        var leader = ContinueLeader(definition.Leader, station);
        var first = ContinueSeed(definition.FirstSeed, station);
        var second = ContinueSeed(definition.SecondSeed, station);
        if (leader is null || first is null || second is null)
            return null;
        var law = (definition as CircularRoundSurface3d)?.RadiusLaw;
        if (law is not null)
            law = ContinueCurve(law, station);
        var provisional = Rebuild(definition, leader, ToSeed(first), ToSeed(second), law);
        var joint = low ? definition.Domain.U.Min : definition.Domain.U.Max;
        var a = Math.Min(joint, station);
        var b = Math.Max(joint, station);
        Span<Vector2d> startRates = stackalloc Vector2d[2];
        Span<Vector2d> endRates = stackalloc Vector2d[2];
        if (!ExactRoundBuilder.TryFindCertificateContacts(provisional, a, SplineKnotSide.Right,
                out var firstStart, out var secondStart, startRates) ||
            !ExactRoundBuilder.TryFindCertificateContacts(provisional, b, SplineKnotSide.Left,
                out var firstEnd, out var secondEnd, endRates) ||
            !OnSupport(definition.First.Surface, firstStart) || !OnSupport(definition.Second.Surface, secondStart) ||
            !OnSupport(definition.First.Surface, firstEnd) || !OnSupport(definition.Second.Surface, secondEnd))
            return null;
        var firstSeed = HermiteSeed(definition.FirstSeed, first, firstStart, firstEnd, startRates[0], endRates[0], a, b, low);
        var secondSeed = HermiteSeed(definition.SecondSeed, second, secondStart, secondEnd, startRates[1], endRates[1], a, b, low);
        return Rebuild(definition, leader, firstSeed, secondSeed, law);
    }

    internal static double[] GetInteriorStations(ProceduralBlendDefinition3d definition, ParameterInterval range) =>
        ReadKnots(definition.FirstSeed).Concat(ReadKnots(definition.SecondSeed))
            .Where(station => range.Min < station && station < range.Max)
            .Distinct().Order().ToArray();

    internal static bool FeetStayOnSupports(ProceduralBlendDefinition3d definition, ParameterInterval span) =>
        CheckFeet(definition, span.Min, SplineKnotSide.Right) && CheckFeet(definition, span.Max, SplineKnotSide.Left);

    private static bool CheckFeet(ProceduralBlendDefinition3d definition, double station, SplineKnotSide side) =>
        ExactRoundBuilder.TryFindCertificateContacts(definition, station, side, out var first, out var second) &&
        OnSupport(definition.First.Surface, first) && OnSupport(definition.Second.Surface, second);

    private static bool OnSupport(ISurface3d support, Point2d uv) =>
        double.IsFinite(uv.X) && double.IsFinite(uv.Y) && (support switch
        {
            BSplineSurface spline => Contains(spline.DomainU, uv.X) && Contains(spline.DomainV, uv.Y),
            HomogeneousBSplineSurface spline => Contains(spline.DomainU, uv.X) && Contains(spline.DomainV, uv.Y),
            _ => true,
        });

    private static bool Contains((double Start, double End) interval, double value) =>
        interval.Start <= value && value <= interval.End;

    private static ProceduralBlendDefinition3d Rebuild(ProceduralBlendDefinition3d source, ICurve3d leader,
        ICurve2d first, ICurve2d second, BSplineCurve? law)
    {
        var domain = ExactRoundBuilder.ReadRoundDefinitionDomain(source.First, source.Second, leader, first, second, law);
        return source switch
        {
            ChamferSurface3d chamfer => new ChamferSurface3d(source.First, source.Second, leader, first, second,
                chamfer.Sizes, domain, source.Tolerance),
            CircularRoundSurface3d => new CircularRoundSurface3d(source.First, source.Second, leader, first, second,
                domain, law, source.Tolerance),
            HighOrderRoundSurface3d high => new HighOrderRoundSurface3d(source.First, source.Second, leader, first, second,
                domain, high.Order, high.Thumbweight, source.Tolerance),
            _ => throw new InvalidOperationException("Unknown procedural blend definition."),
        };
    }

    private static ICurve3d? ContinueLeader(ICurve3d leader, double parameter)
    {
        if (leader.DomainStart <= parameter && parameter <= leader.DomainEnd)
            return leader;
        if (leader is LineSegment3d line)
            return line.ToBSplineCurve(new(Math.Min(0, parameter), Math.Max(1, parameter)));
        if (leader is BSplineCurve spline)
            return ContinueCurve(spline, parameter);
        return leader is HomogeneousBSplineCurve homogeneous && homogeneous.TryToBSplineCurve(out var cartesian)
            ? ContinueCurve(cartesian, parameter) : null;
    }

    private static BSplineCurve? ContinueSeed(ICurve2d seed, double parameter) =>
        ReadSeed(seed) is { } curve ? ContinueCurve(curve, parameter) : null;

    private static BSplineCurve? ReadSeed(ICurve2d seed)
    {
        if (seed is BSplineCurve2d spline)
        {
            if (spline.Degree == 0)
            {
                if (spline.ControlPoints.Length != 1)
                    return null;
                var point = spline.ControlPoints[0];
                return new(1, [new(point.X, point.Y, 0), new(point.X, point.Y, 0)],
                    [spline.DomainStart, spline.DomainStart, spline.DomainEnd, spline.DomainEnd]);
            }
            var points = new Point3d[spline.ControlPoints.Length];
            for (var i = 0; i < points.Length; i++)
                points[i] = new(spline.ControlPoints[i].X, spline.ControlPoints[i].Y, 0);
            return BSplineCurve.FromControlNet(spline.Degree, points, spline.Knots, []);
        }
        return seed is HomogeneousBSplineCurve2d homogeneous && homogeneous.EmbeddedCurve.TryToBSplineCurve(out var rational)
            ? rational : null;
    }

    private static double[] ReadKnots(ICurve2d seed) => seed switch
    {
        BSplineCurve2d spline => spline.Knots.ToArray(),
        HomogeneousBSplineCurve2d rational => rational.Knots.ToArray(),
        _ => [],
    };

    private static BSplineCurve ContinueCurve(BSplineCurve curve, double target)
    {
        if (curve.DomainStart <= target && target <= curve.DomainEnd)
            return curve;
        var low = target < curve.DomainStart;
        var boundary = low ? curve.DomainStart : curve.DomainEnd;
        var source = curve.ClampEndpoint(low);
        var appended = source.ExtendToParameter(target).Extract(new(target, boundary));
        return AppendCurve(source, appended, low);
    }

    private static ICurve2d HermiteSeed(ICurve2d source, BSplineCurve continued, Point2d start, Point2d end,
        Vector2d startRate, Vector2d endRate, double a, double b, bool low)
    {
        var target = low ? a : b;
        if (source.DomainStart <= target && target <= source.DomainEnd)
            return source;
        var curve = ReadSeed(source)!;
        // A seed that originally reached beyond the joint still covers that interval.
        // Continue it by its own end span when this join is already inside the seed.
        if (low ? curve.DomainStart != b : curve.DomainEnd != a)
            return ToSeed(continued);
        var cubic = new BSplineCurve(3,
            [Lift(start), Lift(start.Along(startRate, (b - a) / 3)), Lift(end.Along(endRate, (a - b) / 3)), Lift(end)],
            [a, a, a, a, b, b, b, b]);
        var degree = Math.Max(3, curve.Degree);
        return ToSeed(AppendCurve(curve.ClampEndpoint(low).ElevateDegree(degree), cubic.ElevateDegree(degree), low));

        static Point3d Lift(Point2d point) => new(point.X, point.Y, 0);
    }

    private static BSplineCurve AppendCurve(BSplineCurve source, BSplineCurve piece, bool low)
    {
        var count = source.ControlPoints.Length;
        var added = piece.ControlPoints.Length - 1;
        var points = new Point3d[count + added];
        var weights = source.Weights.IsEmpty && piece.Weights.IsEmpty ? [] : new double[points.Length];
        var knots = new double[source.Knots.Length + added];
        var position = low ? added : 0;
        source.ControlPoints.CopyTo(points.AsSpan(position));
        var addAt = low ? 0 : count;
        piece.ControlPoints.Slice(low ? 0 : 1, added).CopyTo(points.AsSpan(addAt));
        if (weights.Length > 0)
        {
            weights.AsSpan(position, count).Fill(1);
            source.Weights.CopyTo(weights.AsSpan(position));
            var joint = weights[low ? position : count - 1];
            var scale = joint / (piece.Weights.IsEmpty ? 1 : piece.Weights[low ? ^1 : 0]);
            for (var i = 0; i < added; i++)
                weights[addAt + i] = piece.Weights.IsEmpty ? scale : scale * piece.Weights[low ? i : i + 1];
        }
        var cut = low ? source.Degree + 1 : source.Knots.Length - 1;
        source.Knots.Slice(low ? 1 : 0, source.Knots.Length - 1).CopyTo(knots.AsSpan(low ? added + 1 : 0));
        if (low)
            knots.AsSpan(0, added + 1).Fill(piece.DomainStart);
        else
            knots.AsSpan(cut, added + 1).Fill(piece.DomainEnd);
        return BSplineCurve.FromControlNet(source.Degree, points, knots, weights);
    }

    private static ICurve2d ToSeed(BSplineCurve curve)
    {
        if (curve.Weights.IsEmpty)
        {
            var points = new Point2d[curve.ControlPoints.Length];
            for (var i = 0; i < points.Length; i++)
                points[i] = new(curve.ControlPoints[i].X, curve.ControlPoints[i].Y);
            return new BSplineCurve2d(curve.Degree, points, curve.Knots);
        }
        var homogeneous = new HomogeneousPoint2d[curve.ControlPoints.Length];
        for (var i = 0; i < homogeneous.Length; i++)
        {
            var point = curve.ControlPoints[i];
            var weight = curve.Weights[i];
            homogeneous[i] = new(new(point.X * weight, point.Y * weight), weight);
        }
        return new HomogeneousBSplineCurve2d(curve.Degree, homogeneous, curve.Knots);
    }
}
