// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the start and feature rules in solidcore/src/sweep/loft_sections.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public static partial class LoftSectionMatching
{
    private static void MarkLoftFeatures(LoftTracePiece[] pieces, ImmutableArray<bool> joins, CancellationToken token)
    {
        if (joins.IsDefaultOrEmpty)
            return;
        var measured = Array.ConvertAll(pieces, piece => new LoftMeasuredSegment(piece.Segment, piece.Length, cacheChords: false));
        for (var i = 0; i < Math.Min(joins.Length, pieces.Length); i++)
        {
            token.ThrowIfCancellationRequested();
            if (!joins[i])
                continue;
            var previous = measured[(i + pieces.Length - 1) % pieces.Length];
            var a = previous.Tangent(atEnd: true);
            var b = measured[i].Tangent(atEnd: false);
            if (AreLoftTangentsAligned(new(a.X, a.Y, 0), new(b.X, b.Y, 0)))
                pieces[i] = pieces[i] with { IsFeature = false };
        }
    }

    private static LoftTracePiece[] StartAtLoftFeature(WoundLoftSection section, WoundLoftSection? neighbour, CancellationToken token)
    {
        var pieces = section.Pieces;
        var feature = Array.FindIndex(pieces, piece => piece.IsFeature);
        if (feature >= 0)
            return RotateLoftTrace(pieces, feature);
        if (neighbour is not null)
        {
            var target = section.Pairing.Local(neighbour.Pairing.Point(neighbour.Pieces[0].Segment.Start));
            var scale = Math.Max(1, section.Pairing.Scale);
            var best = double.PositiveInfinity;
            var edge = 0;
            var parameter = 0d;
            LoftMeasuredSegment? chosen = null;
            for (var i = 0; i < pieces.Length; i++)
            {
                token.ThrowIfCancellationRequested();
                var measured = new LoftMeasuredSegment(pieces[i].Segment, pieces[i].Length, cacheChords: false);
                var t = NearestLoftFeature(measured, target);
                var distance = measured.Sample(t).Point.DistanceTo(target);
                if (distance < best - 1e-9 * scale)
                    (best, edge, parameter, chosen) = (distance, i, t, measured);
            }
            if (chosen is null)
                throw NoLoftCorrespondence();
            var length = chosen.LengthTo(parameter);
            if (length < LoftMinimumEdge || parameter <= CircleAngleTolerance)
                pieces = RotateLoftTrace(pieces, edge);
            else if (chosen.Length - length < LoftMinimumEdge || parameter >= 1 - CircleAngleTolerance)
                pieces = RotateLoftTrace(pieces, (edge + 1) % pieces.Length);
            else
            {
                var cuts = new double[pieces.Length][];
                Array.Fill(cuts, []);
                cuts[edge] = [parameter];
                pieces = RotateLoftTrace(CutLoftTrace(pieces, cuts), edge + 1);
            }
        }
        pieces[0] = pieces[0] with { IsFeature = true };
        return pieces;
    }

    private static double NearestLoftFeature(LoftMeasuredSegment segment, Point2d target)
    {
        if (segment.Geometry is ProfileArc or ProfileLine)
            return segment.Nearest(target);
        const int samples = 64;
        var index = 0;
        var best = double.PositiveInfinity;
        for (var i = 0; i <= samples; i++)
        {
            var distance = Gap((double)i / samples);
            if (distance < best)
                (best, index) = (distance, i);
        }
        var lower = (double)Math.Max(0, index - 1) / samples;
        var upper = (double)Math.Min(samples, index + 1) / samples;
        var ratio = (Math.Sqrt(5) - 1) / 2;
        for (var i = 0; i < 80; i++)
        {
            var a = upper - ratio * (upper - lower);
            var b = lower + ratio * (upper - lower);
            if (Gap(a) < Gap(b))
                upper = b;
            else
                lower = a;
        }
        var near = .5 * (lower + upper);
        var sampled = (double)index / samples;
        return Gap(near) < best ? near : sampled;

        double Gap(double t) => segment.Sample(t).Point.DistanceTo(target);
    }

    private static (int Start, ImmutableArray<bool> Continuations) ReadMatchedLoftFeatures(LoftTracePiece[][] matched)
    {
        var features = new bool[matched[0].Length];
        foreach (var pieces in matched)
        {
            if (pieces.Length != features.Length)
                throw NoLoftCorrespondence();
            for (var i = 0; i < pieces.Length; i++)
                features[i] |= pieces[i].IsFeature;
        }
        var start = Math.Max(0, Array.IndexOf(features, true));
        var continuation = ImmutableArray.CreateBuilder<bool>(features.Length);
        for (var i = 0; i < features.Length; i++)
            continuation.Add(i != 0 && !features[(i + start) % features.Length]);
        return (start, continuation.MoveToImmutable());
    }

    private static LoftTracePiece[] RotateLoftTrace(LoftTracePiece[] pieces, int first) =>
        first == 0 ? pieces : [.. pieces.AsSpan(first), .. pieces.AsSpan(0, first)];
}
