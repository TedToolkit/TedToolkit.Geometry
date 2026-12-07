// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the analytic normal-line contacts used by sm_EvalDistAndDev in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class CurveOnSurface
{
    private const double GapNormalExtent = 1000;

    private static CurvePointSolution? IntersectGapNormal(ICurve3d target, ParameterInterval domain,
        Line3d normal, double tolerance)
    {
        if (domain.Length == 0)
            return null;
        if (target is Line3d or LineSegment3d)
            return IntersectGapLine(target, domain, normal, tolerance);

        var circle = target switch
        {
            Circle3d full => full,
            CircularArc3d arc => arc.Circle,
            Ellipse3d ellipse when IsCircular(ellipse) => new Circle3d(ellipse.Frame, ellipse.XRadius),
            EllipticalArc3d arc when IsCircular(arc.Ellipse) => new Circle3d(arc.Ellipse.Frame, arc.Ellipse.XRadius),
            _ => default,
        };
        return circle.Radius > 0 ? IntersectGapCircle(target, domain, normal, circle, tolerance) : null;

        static bool IsCircular(Ellipse3d ellipse) => ellipse.XRadius > 0 && ellipse.YRadius > 0 &&
            Math.Abs(ellipse.XRadius - ellipse.YRadius) < Line3d.EffectiveZero * (1 + Math.Max(ellipse.XRadius, ellipse.YRadius));
    }

    private static CurvePointSolution? IntersectGapLine(ICurve3d target, ParameterInterval domain,
        Line3d normal, double tolerance)
    {
        var segment = new LineSegment3d(target.Evaluate(domain.Min), target.Evaluate(domain.Max));
        var normalSegment = new LineSegment3d(normal.Evaluate(-GapNormalExtent), normal.Evaluate(GapNormalExtent));
        Span<Point3d> contacts = stackalloc Point3d[2];
        var count = segment.Intersect(normalSegment, contacts, tolerance);
        if (count == 0)
            return null;

        // In the overlap case the native matcher reads the range's first parameter.
        var fraction = segment.ClosestPointTo(contacts[0]).Parameter;
        if (count == 2)
            fraction = Math.Min(fraction, segment.ClosestPointTo(contacts[1]).Parameter);
        return GapTargetPoint(target, domain, domain.Evaluate(fraction), normal.Origin);
    }

    private static CurvePointSolution? IntersectGapCircle(ICurve3d target, ParameterInterval domain,
        Line3d normal, Circle3d circle, double tolerance)
    {
        const double sineOfTenDegrees = .17364817766693033;
        var seedTolerance = Math.Min(tolerance, double.MaxValue / 16) * 10;
        Span<double> trials = stackalloc double[2];
        int count;
        var dot = Math.Abs(normal.Direction.Dot(circle.Frame.ZAxis));
        if (dot > sineOfTenDegrees)
        {
            if (!normal.TryIntersectPlane(circle.Center, circle.Frame.ZAxis, out trials[0]))
                return null;
            count = 1;
        }
        else if (!circle.TryIntersectProjectedLine(normal, trials, out count, seedTolerance))
        {
            return null;
        }

        var bestDepth = double.PositiveInfinity;
        CurvePointSolution? best = null;
        for (var i = 0; i < count; i++)
        {
            var guess = circle.Frame.EvaluatePlane(circle.Frame.DropToPlane(normal.Evaluate(trials[i])));
            if (!guess.IsFinite)
                continue;
            var search = new CurvePointSearchOptions(CurvePointQuery.Intersect,
                seedTolerance + Line3d.EffectiveZero * (1 + guess.MaximumMagnitude));
            foreach (var hit in target.SolvePoint(guess, search, domain))
            {
                var candidate = GapTargetPoint(target, domain, hit.Parameters.Min, normal.Origin);
                var (depth, separation) = DistanceToGapNormal(candidate.Point, normal);
                var cushion = Line3d.EffectiveZero * (1 + candidate.Point.MaximumMagnitude);
                if (dot > Line3d.EffectiveZero && separation < seedTolerance && separation > tolerance / 100)
                {
                    var projected = new NormalProjectionCurve(target, normal);
                    if (BSplineCurve.SolveLocalPointExtremum(projected, default, hit.Parameters.Min, default, domain) is { } refined)
                    {
                        var next = GapTargetPoint(target, domain, refined.Parameters.Min, normal.Origin);
                        var (nextDepth, nextSeparation) = DistanceToGapNormal(next.Point, normal);
                        if (nextSeparation < separation)
                            (candidate, depth, separation) = (next, nextDepth, nextSeparation);
                    }
                }
                if (separation <= tolerance + cushion && Math.Abs(depth) < bestDepth)
                {
                    bestDepth = Math.Abs(depth);
                    best = candidate;
                }
            }
        }
        return best;
    }

    private static (double Depth, double Separation) DistanceToGapNormal(Point3d point, Line3d normal)
    {
        var offset = point.OffsetFrom(normal.Origin);
        var depth = offset.Dot(normal.Direction);
        return (depth, offset.Subtract(normal.Direction.Scale(Math.Clamp(depth, -GapNormalExtent, GapNormalExtent))).Length);
    }

    private static CurvePointSolution GapTargetPoint(ICurve3d target, ParameterInterval domain, double parameter, Point3d sample)
    {
        var side = CurveGapQueries.SampleSide(target, domain, parameter);
        var point = target.Evaluate(parameter, side);
        var distance = point.OffsetFrom(sample).Length;
        if (!double.IsFinite(distance))
            throw new ArithmeticException("The measured gap exceeds the finite coordinate range.");
        return new(new(parameter), point, distance) { Side = side };
    }

    private sealed class NormalProjectionCurve(ICurve3d target, Line3d normal) : ICurve3d
    {
        public double DomainStart => target.DomainStart;

        public double DomainEnd => target.DomainEnd;

        public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side)
        {
            var jet = target.EvaluateJet(parameter, side);
            return new(Project(jet.Position.OffsetFrom(normal.Origin)).AsPoint(), Project(jet.FirstDerivative),
                Project(jet.SecondDerivative), null);
        }

        private Vector3d Project(Vector3d value) => value.Subtract(normal.Direction.Scale(value.Dot(normal.Direction)));
    }
}
