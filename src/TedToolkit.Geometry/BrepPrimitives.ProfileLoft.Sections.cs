// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts primitive/primitive_creation/p2/skin.rs and p3/construct.rs.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    private sealed record LoftCurvePiece(BSplineCurve Curve, int Source);
    private sealed record JoinedLoftLoop(BSplineCurve Curve, double[] Breaks, int[] Sources);
    private sealed record LoftRegion(LoftCurvePiece[][] Loops, Plane3d Plane, int[] Parents);

    private static (JoinedLoftLoop[][] Layers, LoftRegion[]? Regions) PrepareProfileLoft(BSplineCurve[][] sections,
        double tolerance, CancellationToken cancellationToken)
    {
        var regions = new LoftRegion?[sections.Length];
        var offset = 0;
        for (var i = 0; i < sections.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (sections[i].All(curve => FitsSweepPoint(curve, curve.ControlPoints[0], 0)))
                throw new ArgumentException("A loft section must contain at least one noncollapsed curve.", nameof(sections));
            regions[i] = ReadLoftRegion(sections[i], offset, tolerance);
            offset += sections[i].Length;
        }
        if (regions.All(region => region is not null))
        {
            var planar = Array.ConvertAll(regions, region => region!);
            return (JoinPlanarLoftLayers(sections, planar, tolerance, cancellationToken), planar);
        }

        var wires = new JoinedLoftLoop[sections.Length];
        var closed = new bool[sections.Length];
        offset = 0;
        for (var i = 0; i < sections.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var pieces = OrderLoftWire(sections[i], offset, tolerance, cancellationToken);
            wires[i] = JoinLoftPieces(pieces);
            var curve = wires[i].Curve;
            closed[i] = curve.ControlPoints[0].OffsetFrom(curve.ControlPoints[^1]).Length <= tolerance;
            offset += sections[i].Length;
        }
        if (closed.Any(value => value) && closed.Any(value => !value))
            throw new ArgumentException("The sections must all be open wires or all closed loops.", nameof(sections));
        return ([wires], null);
    }

    private static LoftRegion? ReadLoftRegion(BSplineCurve[] section, int offset, double tolerance)
    {
        if (!CurveLoops.TryOrder(section, out var ordering, tolerance))
            return null;
        if (!CurveLoops.TryGroupPlanarRegions(section, ordering, out var grouping, tolerance) || grouping.RegionLoopCounts.Length != 1)
            throw new ArgumentException("A planar loft section must describe one planar region.", nameof(section));

        var loops = new LoftCurvePiece[grouping.Loops.CurveCounts.Length][];
        var position = 0;
        for (var i = 0; i < loops.Length; i++)
        {
            var loop = new LoftCurvePiece[grouping.Loops.CurveCounts[i]];
            for (var j = 0; j < loop.Length; j++)
            {
                var use = grouping.Loops.Curves[position++];
                var curve = section[use.CurveIndex];
                // The native planar face starts its loop at the edge that closed it.
                // Keep that phase when joining sections with different knot or curve counts.
                loop[(j + 1) % loop.Length] = new(use.Reversed ? curve.Reverse() : curve, offset + use.CurveIndex);
            }
            loops[i] = loop;
        }
        return new(loops, ordering.Plane, grouping.ParentLoopIndices);
    }

    private static JoinedLoftLoop[][] JoinPlanarLoftLayers(BSplineCurve[][] sections, LoftRegion[] regions,
        double tolerance, CancellationToken cancellationToken)
    {
        var layers = new JoinedLoftLoop[regions[0].Loops.Length][];
        for (var i = 0; i < layers.Length; i++)
            layers[i] = new JoinedLoftLoop[regions.Length];
        var previousNormal = regions[0].Plane.Normal;
        for (var i = 0; i < regions.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var region = regions[i];
            if (!regions[0].Parents.AsSpan().SequenceEqual(region.Parents))
                throw new ArgumentException("Every loft section must have corresponding outer and inner loops.", nameof(sections));
            var normal = region.Plane.Normal;
            var align = false;
            var reverse = false;
            if (i > 0)
            {
                var prior = regions[i - 1];
                var turned = previousNormal.Cross(normal).Length > 1e-12;
                var step = turned
                    ? ReadLoftSectionCentroid(sections[i], tolerance).OffsetFrom(ReadLoftSectionCentroid(sections[i - 1], tolerance))
                    : region.Plane.Origin.OffsetFrom(prior.Plane.Origin);
                reverse = Plane3d.SectionsFaceBack(previousNormal, default, normal, step.AsPoint());
                align = reverse || turned;
            }
            for (var layer = 0; layer < layers.Length; layer++)
            {
                var loop = region.Loops[layer];
                layers[layer][i] = align ? AlignProfileLoftLoop(loop, layers[layer][i - 1].Curve, reverse, cancellationToken) : JoinLoftPieces(loop);
            }
            previousNormal = reverse ? normal.Scale(-1) : normal;
        }
        return layers;
    }

    private static JoinedLoftLoop AlignProfileLoftLoop(LoftCurvePiece[] pieces, BSplineCurve previous, bool reverse,
        CancellationToken cancellationToken)
    {
        if (pieces.Length == 1)
        {
            var source = pieces[0];
            var curve = source.Curve;
            var knots = curve.Knots.ToArray().Distinct().Where(k => curve.DomainStart <= k && k <= curve.DomainEnd).ToArray();
            pieces = Enumerable.Range(1, knots.Length - 1).Select(i =>
                new LoftCurvePiece(curve.Extract(new(knots[i - 1], knots[i])), source.Source)).ToArray();
        }
        if (reverse)
            pieces = pieces.Reverse().Select(piece => piece with { Curve = piece.Curve.Reverse() }).ToArray();

        JoinedLoftLoop? best = null;
        var least = double.PositiveInfinity;
        for (var shift = 0; shift < pieces.Length; shift++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var rotated = shift == 0 ? pieces : [.. pieces.AsSpan(shift), .. pieces.AsSpan(0, shift)];
            var candidate = JoinLoftPieces(rotated);
            var curve = candidate.Curve;
            var score = 0d;
            var last = curve.DomainStart;
            foreach (var knot in curve.Knots)
            {
                if (knot <= last)
                    continue;
                score += Distance(last) + Distance(double.Lerp(last, knot, .5));
                last = knot;
            }
            if (best is null || score < least)
                (least, best) = (score, candidate);

            double Distance(double t)
            {
                var fraction = (t - curve.DomainStart) / (curve.DomainEnd - curve.DomainStart);
                return curve.Evaluate(t).OffsetFrom(previous.Evaluate(double.Lerp(previous.DomainStart, previous.DomainEnd, fraction))).Length;
            }
        }
        return best!;
    }

    private static LoftCurvePiece[] OrderLoftWire(BSplineCurve[] curves, int offset, double tolerance,
        CancellationToken cancellationToken)
    {
        var start = Array.ConvertAll(curves, curve => curve.Evaluate(curve.DomainStart));
        var end = Array.ConvertAll(curves, curve => curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left));
        var chain = new LinkedList<LoftCurvePiece>();
        chain.AddLast(new LoftCurvePiece(curves[0], offset));
        var used = new bool[curves.Length];
        used[0] = true;
        Extend(end[0], atStart: false);
        Extend(start[0], atStart: true);
        if (chain.Count != curves.Length)
            throw new ArgumentException("Each wire section must join into one continuous chain.", nameof(curves));
        return chain.ToArray();

        void Extend(Point3d connection, bool atStart)
        {
            while (chain.Count < curves.Length)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var smallest = tolerance;
                var best = -1;
                var reverse = false;
                for (var i = 0; i < curves.Length; i++)
                {
                    if (used[i])
                        continue;
                    var forward = connection.OffsetFrom(atStart ? end[i] : start[i]).Length;
                    var backward = connection.OffsetFrom(atStart ? start[i] : end[i]).Length;
                    var gap = Math.Min(forward, backward);
                    if (gap < smallest || best < 0 && gap == smallest)
                        (smallest, best, reverse) = (gap, i, backward < forward);
                }
                if (best < 0)
                    break;
                used[best] = true;
                var piece = new LoftCurvePiece(reverse ? curves[best].Reverse() : curves[best], offset + best);
                if (atStart)
                    chain.AddFirst(piece);
                else
                    chain.AddLast(piece);
                connection = atStart == reverse ? end[best] : start[best];
            }
        }
    }

    private static JoinedLoftLoop JoinLoftPieces(LoftCurvePiece[] pieces)
    {
        var breaks = new double[pieces.Length + 1];
        var segments = new BSplineJoinSegment[pieces.Length];
        var sources = new int[pieces.Length];
        for (var i = 0; i < pieces.Length; i++)
        {
            var piece = pieces[i];
            var curve = piece.Curve;
            breaks[i + 1] = breaks[i] + (curve.DomainEnd - curve.DomainStart);
            var bounded = curve.Reparameterize(new(breaks[i], breaks[i + 1]));
            segments[i] = new(bounded);
            sources[i] = piece.Source;
        }
        return new(BSplineCurve.Join(segments) ?? throw new ArgumentException("Neighboring loft curves do not join."), breaks, sources);
    }
}
