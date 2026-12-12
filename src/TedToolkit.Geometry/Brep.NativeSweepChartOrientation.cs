// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep/p3.rs::orient_body in the unify-only mode of whole-body sweep.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    // Native sweep invokes this before wire-piece merges. The source face order and stored radial
    // sectors must still describe that stitched snapshot. A gathered-both-sides result leaves
    // every chart unchanged when the caller accepts the soft status for a spine.
    private bool TryReadSweepChartSwaps(ReadOnlySpan<BrepFaceId> sourceFaceOrder, ReadOnlySpan<bool> initialChartReversed,
        out BrepFaceId[] swaps,
        CancellationToken cancellationToken)
    {
        if (sourceFaceOrder.Length != _faces.Length || initialChartReversed.Length != _faces.Length)
            throw new InvalidOperationException("The source face list must cover the stitched sweep snapshot.");

        swaps = [];
        var marked = new bool[_faces.Length];
        var swapFaces = new List<BrepFaceId>();
        var processed = 0;
        foreach (var face in sourceFaceOrder)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (processed >= sourceFaceOrder.Length)
                break;
            if (marked[face.Index])
                continue;

            processed++;
            marked[face.Index] = true;
            var seed = new BrepFaceUse(face, initialChartReversed[face.Index]);
            var remaining = sourceFaceOrder.Length - processed;
            var adjacent = Collect(seed, limitNormalAngle: false);
            if (adjacent.Count > remaining)
            {
                adjacent = Collect(seed, limitNormalAngle: true);
                if (adjacent.Count > remaining)
                    return false;
            }
            processed += adjacent.Count;

            var same = new List<BrepFaceId> { face };
            var reverse = new List<BrepFaceId>();
            foreach (var other in adjacent)
            {
                marked[other.Face.Index] = true;
                (other.IsReversed ^ initialChartReversed[other.Face.Index] ? reverse : same).Add(other.Face);
            }
            swapFaces.AddRange(reverse.Count > same.Count ? same : reverse);
        }
        swaps = [.. swapFaces];
        return true;

        List<BrepFaceUse> Collect(BrepFaceUse start, bool limitNormalAngle)
        {
            var visited = new HashSet<BrepFaceUse> { start };
            var pending = new Stack<BrepFaceUse>();
            var output = new List<BrepFaceUse>();
            pending.Push(start);
            while (pending.TryPop(out var side))
            {
                cancellationToken.ThrowIfCancellationRequested();
                var loops = GetFace(side.Face).Loops;
                for (var li = 0; li < loops.Length; li++)
                {
                    var loop = GetLoop(loops[li]);
                    for (var ordinal = 0; ordinal < loop.TrimCount; ordinal++)
                    {
                        var ti = side.IsReversed ? loop.TrimCount - 1 - ordinal : ordinal;
                        var trim = loop.GetTrim(ti);
                        if (!trim.Edge.HasValue)
                            continue;
                        var occurrence = new BrepEdgeUseReference(side.Face, li, ti, trim.IsReversed);
                        var (opposite, otherSide, edge, lamina) = ReadRadialSector(occurrence, side);
                        if (lamina || opposite is not { } other || visited.Contains(otherSide) ||
                            limitNormalAngle && !PassesSweepNormalLimit(occurrence, side, other, otherSide, edge))
                            continue;
                        visited.Add(otherSide);
                        pending.Push(otherSide);
                        output.Add(otherSide);
                    }
                }
            }
            return output;
        }
    }

    private bool PassesSweepNormalLimit(BrepEdgeUseReference first, BrepFaceUse firstSide,
        BrepEdgeUseReference second, BrepFaceUse secondSide, BrepEdge edge)
    {
        const double limit = Math.PI * (11d / 12);
        ReadOnlySpan<double> samples = [edge.Interval.Min, edge.Interval.Midpoint, edge.Interval.Max];
        foreach (var parameter in samples)
        {
            // The native ignored binormal status leaves the angle at zero on a normal failure.
            if (TryGetEdgeUseBinormal(first, parameter, firstSide, out var a, projectWhenTrimMissing: true) &&
                TryGetEdgeUseBinormal(second, parameter, secondSide, out var b, projectWhenTrimMissing: true) &&
                a.FaceNormal.AngleTo(b.FaceNormal) > limit)
                return false;
        }
        return true;
    }
}
