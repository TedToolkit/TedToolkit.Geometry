// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmCrvOnSurf::DropPoint in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class CurveOnSurface
{
    internal bool HasConstantPointDropGeometry =>
        ParameterCurve.ControlPoints.IndexOfAnyExcept(ParameterCurve.ControlPoints[0]) < 0 ||
        Surface.ControlPoints.IndexOfAnyExcept(Surface.ControlPoints[0]) < 0;

    internal (Point3d Point, Vector3d Tangent, Vector3d Second) EvaluatePointDropJet(double parameter, SplineKnotSide side)
    {
        TryGetBreakSite(parameter, out var site);
        var limit = side == SplineKnotSide.Left ? site.Left : site.Right;
        var sample = EvaluateJetAtLimit(parameter, side, limit, order: 2);
        return (sample.Position, sample.FirstDerivative, sample.SecondDerivative);
    }

    internal CurvePointSolution? FindPointDrop(Point3d target, CurvePointSearchOptions search, ParameterInterval range)
    {
        CurvePointSolution? best = null;
        ConsiderLimit(range.Min, range.Min == DomainEnd ? SplineKnotSide.Left : SplineKnotSide.Right);
        if (range.Length == 0)
            return best;
        ConsiderLimit(range.Max, SplineKnotSide.Left);
        var cuts = ReadBreakSites();
        foreach (var site in cuts)
        {
            var parameter = site.Break.Parameter;
            if (range.Min < parameter && parameter < range.Max)
            {
                ConsiderLimit(parameter, SplineKnotSide.Left);
                ConsiderLimit(parameter, SplineKnotSide.Right);
            }
        }

        BSplineCurve? fitted;
        CurvePointSolution[] stationary;
        try
        {
            var approximation = this.ApproximateAsSpline(5e-6, [range.Min, range.Max], new(MatchParameterization: true));
            fitted = (BSplineCurve)approximation.Curve;
            stationary = fitted.SolvePointInSpans(target, new(CurvePointQuery.Normal), range);
        }
        catch (ArithmeticException)
        {
            fitted = null;
            stationary = [];
        }

        if (fitted is not null)
        {
            ConsiderSeed(ClosestControlSeed(fitted, target), range);
            foreach (var hint in stationary)
            {
                var seed = hint.Parameters.Evaluate(.5);
                var branch = FindSeedBranch(cuts, range, seed, hint.Side);
                ConsiderSeed(seed, branch);
            }
        }
        else
        {
            // Keep trials inside smooth pieces when a spatial approximation cannot be constructed.
            var start = range.Min;
            foreach (var site in cuts)
            {
                var end = site.Break.Parameter;
                if (start < end && end < range.Max)
                {
                    TryPiece(start, end);
                    start = end;
                }
            }
            TryPiece(start, range.Max);
        }
        return best;

        void TryPiece(double start, double end)
        {
            var interval = new ParameterInterval(start, end);
            foreach (var fraction in new[] { .2, .5, .8 })
                ConsiderSeed(interval.Evaluate(fraction), interval);
        }

        void ConsiderSeed(double seed, ParameterInterval branch)
        {
            if (BSplineCurve.SolveLocalPointExtremum(this, target, branch.Clamp(seed), search, branch) is { } reached)
                Choose(reached);
        }

        void ConsiderLimit(double parameter, SplineKnotSide side)
        {
            var (point, tangent) = EvaluateFitBoundary(parameter, side);
            var gap = point.OffsetFrom(target);
            var distance = gap.Length;
            if (!double.IsFinite(distance))
                throw new ArithmeticException("The curve-point distance exceeds the finite range.");
            if (search.Query == CurvePointQuery.Normal && gap.TryNormalizeDirection(out var offset) &&
                tangent.TryNormalizeDirection(out var direction) && Math.Abs(offset.Dot(direction)) >= 1e-8)
                return;
            Choose(new(new(parameter), point, distance) { Side = side });
        }

        void Choose(CurvePointSolution candidate)
        {
            if (best is not { } previous || candidate.Distance < previous.Distance ||
                candidate.Distance == previous.Distance && candidate.Parameters.Min < previous.Parameters.Min)
                best = candidate;
        }
    }

    private static ParameterInterval FindSeedBranch(BreakSite[] cuts, ParameterInterval range, double seed, SplineKnotSide side)
    {
        var lower = 0;
        var upper = cuts.Length;
        while (lower < upper)
        {
            var mid = lower + (upper - lower) / 2;
            var cut = cuts[mid].Break.Parameter;
            if (cut < seed || cut == seed && side == SplineKnotSide.Right)
                lower = mid + 1;
            else
                upper = mid;
        }
        var begin = lower > 0 ? Math.Max(range.Min, cuts[lower - 1].Break.Parameter) : range.Min;
        var end = lower < cuts.Length ? Math.Min(range.Max, cuts[lower].Break.Parameter) : range.Max;
        return new(begin, end);
    }

    private static double ClosestControlSeed(BSplineCurve spline, Point3d target)
    {
        var targetVector = ScaledVector3d.From(new(target.X, target.Y, target.Z));
        var best = default(ScaledNumber);
        var closest = 0;
        var points = spline.ControlPoints;
        for (var i = 0; i < points.Length; i++)
        {
            var point = points[i];
            var delta = ScaledVector3d.From(new(point.X, point.Y, point.Z)).Subtract(targetVector);
            var squared = delta.Dot(delta);
            if (i == 0 || !best.MagnitudeWithin(squared))
                (best, closest) = (squared, i);
        }
        return spline.GetGrevilleAbscissa(closest);
    }
}
