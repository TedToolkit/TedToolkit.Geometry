// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts cross-tangent construction and skin fitting in N_CreateSweepScale and
// N_CreateSkinSrfBoundaryContinuity, USD BRep v1.0.2.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private static BSplineSurface FitSweepPiece(BSplineCurve profile, SweepPathPiece piece,
        SweepFrameSequence frames, BSplineCurve? scale, BSplineCurve? normalField, int degree, double tolerance,
        SweepRail? rail = null, bool preservePathParameters = false)
    {
        var sections = PlaceSweepSections(profile, piece.Sites, frames, scale);
        var startVectors = Array.Empty<Vector3d>();
        var endVectors = Array.Empty<Vector3d>();
        var constrain = degree > 1;
        if (constrain)
        {
            var first = piece.Sites[0];
            var last = piece.Sites[^1];
            var startRate = SweepRate(piece.Curve, first, frames.At(first), frames, scale, normalField, SplineKnotSide.Right);
            var endRate = SweepRate(piece.Curve, last, frames.At(last), frames, scale, normalField, SplineKnotSide.Left);
            var startScale = preservePathParameters ? (Start: 1d, End: 1d) : SweepBoundaryScale(profile, sections, startRate, rail);
            var endScale = preservePathParameters ? (Start: 1d, End: 1d) : SweepBoundaryScale(profile, sections, endRate, rail);
            if (startScale.Start != startScale.End || endScale.Start != endScale.End)
            {
                (profile, startVectors, endVectors) = SweepScaledBoundaryFields(profile, startRate, endRate, startScale, endScale);
                sections = PlaceSweepSections(profile, piece.Sites, frames, scale);
            }
            else
            {
                startVectors = new Vector3d[profile.ControlPoints.Length];
                endVectors = new Vector3d[startVectors.Length];
                for (var i = 0; i < startVectors.Length; i++)
                {
                    startVectors[i] = startRate.Apply(profile.ControlPoints[i]).Scale(startScale.Start);
                    endVectors[i] = endRate.Apply(profile.ControlPoints[i]).Scale(endScale.Start);
                }
            }
        }

        var sites = rail is null && !preservePathParameters ? GetLoftSites(sections, requireTransverseVariation: false) : piece.Sites;
        var denominator = rail is not null && !rail.Curve.Weights.IsEmpty ? SweepRailDenominator(rail.Curve) : null;
        var weightsAtSites = new double[sites.Length];
        for (var i = 0; i < sites.Length; i++)
            weightsAtSites[i] = denominator?.Evaluate(sites[i]).X ?? 1d;
        var startWeightRate = denominator?.EvaluateWithDerivative(sites[0]).Derivative.X ?? 0d;
        var endWeightRate = denominator?.EvaluateWithDerivative(sites[^1], SplineKnotSide.Left).Derivative.X ?? 0d;
        var endConstraints = constrain ? 1 : 0;
        var knots = BSplineCurve.AverageInterpolationKnots(sites, degree, endConstraints, endConstraints);
        var countU = sites.Length + 2 * endConstraints;
        var countV = profile.ControlPoints.Length;
        if ((long)countU * countV > Array.MaxLength)
            throw new ArgumentException("The sweep control grid exceeds the supported array size.");
        var controls = new Point3d[countU * countV];
        var weights = rail is not null || profile.Weights.IsEmpty ? [] : new double[controls.Length];
        var system = CreateLoftCollocation(sites, knots, degree, rational: false, endDerivatives: constrain);
        var line = new Point3d[countU];
        for (var v = 0; v < countV; v++)
        {
            var first = sections[0].ControlPoints[v].OffsetFrom(default);
            var last = sections[^1].ControlPoints[v].OffsetFrom(default);
            system.SetValue(0, first.Scale(weightsAtSites[0]));
            for (var u = 1; u < sites.Length - 1; u++)
                system.SetValue(u + endConstraints, sections[u].ControlPoints[v].OffsetFrom(default).Scale(weightsAtSites[u]));
            system.SetValue(countU - 1, last.Scale(weightsAtSites[^1]));
            if (constrain)
            {
                var startNumerator = startVectors[v].Scale(weightsAtSites[0]).Add(first.Scale(startWeightRate));
                var endNumerator = endVectors[v].Scale(weightsAtSites[^1]).Add(last.Scale(endWeightRate));
                system.SetValue(1, startNumerator.Scale((knots[degree + 1] - knots[1]) / degree));
                system.SetValue(countU - 2, endNumerator.Scale((knots[^2] - knots[countU - 1]) / degree));
            }
            system.Solve(line);
            for (var u = 0; u < line.Length; u++)
            {
                controls[u * countV + v] = line[u];
                if (weights.Length != 0)
                    weights[u * countV + v] = profile.Weights[v];
            }
        }
        var surface = new BSplineSurface(degree, profile.Degree, controls, knots, profile.Knots, weights);
        if (rail is not null)
            return AttachSweepRail(surface, profile, rail);
        if (preservePathParameters)
            return surface;
        ReadOnlySpan<double> protectedKnots = constrain ? [knots[degree + 1], knots[countU - 1]] : [];
        return surface.RemoveKnots(tolerance, removeV: false, protectedKnotsU: protectedKnots).Surface;
    }

    private static BSplineCurve[] PlaceSweepSections(BSplineCurve profile, double[] sites,
        SweepFrameSequence frames, BSplineCurve? scale)
    {
        var sections = new BSplineCurve[sites.Length];
        var points = new Point3d[profile.ControlPoints.Length];
        for (var i = 0; i < sections.Length; i++)
        {
            var frame = frames.At(sites[i]);
            var factor = scale?.Evaluate(sites[i]) ?? new Point3d(1, 1, 1);
            for (var j = 0; j < points.Length; j++)
            {
                points[j] = frame.Place(profile.ControlPoints[j], factor);
                if (!points[j].IsFinite)
                    throw new ArithmeticException("A placed sweep section exceeds the finite coordinate range.");
            }
            sections[i] = new(profile.Degree, points, profile.Knots, profile.Weights);
        }
        return sections;
    }

    private static (double Start, double End) SweepBoundaryScale(BSplineCurve profile, BSplineCurve[] sections,
        SweepFrameRate rate, SweepRail? rail)
    {
        var startLength = 0d;
        var endLength = 0d;
        for (var i = 1; i < sections.Length; i++)
        {
            startLength += sections[i].ControlPoints[0].OffsetFrom(sections[i - 1].ControlPoints[0]).Length;
            endLength += sections[i].ControlPoints[^1].OffsetFrom(sections[i - 1].ControlPoints[^1]).Length;
        }
        var a = rate.Apply(profile.ControlPoints[0]).Length;
        var b = rate.Apply(profile.ControlPoints[^1]).Length;
        if (a == 0 || b == 0)
            return (1, 1);
        if (rail is not null)
        {
            var speed = rate.Origin.Length;
            if (rail.AtStart)
            {
                var other = endLength * (speed / startLength);
                var guide = speed / a;
                return SweepLengthsAgree(b, other, .92) ? (guide, guide) : (guide, other / b);
            }
            else
            {
                var other = startLength * (speed / endLength);
                var guide = speed / b;
                return SweepLengthsAgree(a, other, .92) ? (guide, guide) : (other / a, guide);
            }
        }
        if (SweepLengthsAgree(a, startLength, .92) && SweepLengthsAgree(b, endLength, .92))
            return (1, 1);
        var start = startLength / a;
        var end = endLength / b;
        if (SweepLengthsAgree(startLength, endLength, .88))
            return (.5 * start + .5 * end, .5 * start + .5 * end);
        return (start, end);
    }

    private static bool SweepLengthsAgree(double a, double b, double ratio) => Math.Min(a, b) >= ratio * Math.Max(a, b);

    private static (BSplineCurve Profile, Vector3d[] Start, Vector3d[] End) SweepScaledBoundaryFields(
        BSplineCurve profile, SweepFrameRate startRate, SweepFrameRate endRate,
        (double Start, double End) startScale, (double Start, double End) endScale)
    {
        var degree = profile.Degree + 1;
        var domain = new ParameterInterval(profile.DomainStart, profile.DomainEnd);
        var points = new List<Point3d>();
        var weights = new List<double>();
        var knots = new List<double>();
        var start = new List<Vector3d>();
        var end = new List<Vector3d>();
        for (var span = profile.Degree; span < profile.ControlPoints.Length; span++)
        {
            var a = profile.Knots[span];
            var b = profile.Knots[span + 1];
            if (a == b)
                continue;
            var bezier = profile.Extract(new(a, b));
            var elevated = bezier.ElevateDegree(degree);
            var from = (a - domain.Min) / domain.Length;
            var to = (b - domain.Min) / domain.Length;
            var first = points.Count == 0 ? 0 : 1;
            if (first != 0)
                knots.RemoveAt(knots.Count - 1);
            knots.AddRange(elevated.Knots[(first == 0 ? 0 : degree + 1)..]);
            points.AddRange(elevated.ControlPoints[first..]);
            if (!elevated.Weights.IsEmpty)
                weights.AddRange(elevated.Weights[first..]);
            for (var j = first; j <= degree; j++)
            {
                var denominator = elevated.Weights.IsEmpty ? 1d : elevated.Weights[j];
                var leftIndex = Math.Min(j, degree - 1);
                var rightIndex = Math.Max(0, j - 1);
                var leftWeight = bezier.Weights.IsEmpty ? 1d : bezier.Weights[leftIndex];
                var rightWeight = bezier.Weights.IsEmpty ? 1d : bezier.Weights[rightIndex];
                var fraction = j / (double)degree;
                var left = (1 - fraction) * (leftWeight / denominator);
                var right = fraction * (rightWeight / denominator);
                var p = bezier.ControlPoints[leftIndex];
                var q = bezier.ControlPoints[rightIndex];
                start.Add(startRate.Apply(p).Scale(left * double.Lerp(startScale.Start, startScale.End, from))
                    .Add(startRate.Apply(q).Scale(right * double.Lerp(startScale.Start, startScale.End, to))));
                end.Add(endRate.Apply(p).Scale(left * double.Lerp(endScale.Start, endScale.End, from))
                    .Add(endRate.Apply(q).Scale(right * double.Lerp(endScale.Start, endScale.End, to))));
            }
        }
        var elevatedProfile = new BSplineCurve(degree, CollectionsMarshal.AsSpan(points), CollectionsMarshal.AsSpan(knots),
            CollectionsMarshal.AsSpan(weights));
        return (elevatedProfile, start.ToArray(), end.ToArray());
    }
}
