// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-tess/src/mesher/mod.rs::relax_crowded_faces and size.rs::Turn::relaxed.

namespace TedToolkit.Geometry.Tess;

public static partial class BrepTessellator
{
    private sealed partial class Plan
    {
        private const int MaximumAngleBoundarySpans = 4096;
        private const int MaximumAngleRelaxations = 4;
        private Dictionary<int, BrepTessellationOptions>? _relaxedEdgeOptions;
        private bool _plannedAvailableFacetAngles;

        private AdaptiveEdgeRead[]? ReadAvailableFacetAngles(Refusals failed)
        {
            if (_plannedAvailableFacetAngles || !CheckAuthoredTrimRanges ||
                options is not { FacetAngleRadians: not null, MinimumTriangleAngleRadians: null, MaximumEdgeLengthAt: null } settings)
                return null;

            _plannedAvailableFacetAngles = true;
            var selected = Enumerable.Range(0, _edges.Length)
                .Where(index => !failed.Edges.ContainsKey(index) && _edges[index].Vertices.IsDefault).ToHashSet();
            // Native counts each face before its boundary is attempted. An unavailable edge contributes no spans.
            return ReadCrowdedFacetAngles(selected, orientations: null, includeOpenGeometry: true, settings);
        }

        private AdaptiveEdgeRead[]? ReadCrowdedFacetAngles(HashSet<int> selected, int[]? orientations,
            bool includeOpenGeometry, BrepTessellationOptions settings)
        {
            var curved = selected.Where(index => !IsAffineSegment(body.GetEdge(new(index)).Curve)).ToHashSet();
            if (curved.Count == 0)
                return null;

            // Keep these as raw samples until all selected faces have agreed on each shared edge.
            var available = orientations is null;
            var readings = ReadAdaptiveEdges(selected, settings,
                deferFailures: !available || settings.MaximumPlanningDegreeOfParallelism == 1);
            var angle = settings.FacetAngleRadians!.Value;
            for (var level = 1; level <= MaximumAngleRelaxations; level++)
            {
                var candidates = new SortedSet<int>();
                for (var face = 0; face < body.Faces.Length; face++)
                {
                    if (orientations is not null)
                    {
                        if (Math.Abs(orientations[face]) > 1)
                            break;
                        if (!includeOpenGeometry && orientations[face] == 0)
                            continue;
                    }

                    var loops = body.GetFace(new(face)).Loops;
                    if (!IsCrowded(loops))
                        continue;

                    foreach (var loop in loops)
                        foreach (var use in body.GetLoop(loop).Edges)
                            if (curved.Contains(use.Edge.Index) && readings[use.Edge.Index].Nodes is not null)
                                candidates.Add(use.Edge.Index);
                }

                if (candidates.Count == 0)
                    break;

                var doubled = Math.ScaleB(angle, level);
                double? turn = level < MaximumAngleRelaxations && doubled < Math.PI ? doubled : null;
                var relaxed = new BrepTessellationOptions(settings.ChordTolerance, turn, settings.MaximumEdgeLength);
                foreach (var index in candidates)
                {
                    var id = new BrepEdgeId(index);
                    try
                    {
                        var nodes = ReadAdaptiveSamples(id, body.GetEdge(id), settings, out var limit, edgeOptions: relaxed);
                        // Available faces validate authored lifts at the selected stations. Keep the last grid
                        // when coarsening would add a station or introduce a sampling limit.
                        if (available && (limit is not null || !IsCoarserSubsequence(readings[index].Nodes!, nodes)))
                            continue;
                        readings[index] = new(nodes, limit);
                        (_relaxedEdgeOptions ??= [])[index] = relaxed;
                    }
                    catch (Exception error) when (IsGeometryRefusal(error))
                    {
                        // Keep the last successfully sampled edge and its limit.
                    }
                }
            }

            return readings;

            bool IsCrowded(ReadOnlySpan<BrepLoopId> loops)
            {
                var spans = 0;
                foreach (var loop in loops)
                    foreach (var use in body.GetLoop(loop).Edges)
                    {
                        if (readings[use.Edge.Index].Nodes is { Length: > 1 } nodes)
                            spans += nodes.Length - 1;
                        if (spans > MaximumAngleBoundarySpans)
                            return true;
                    }

                return false;
            }
        }

        private static bool IsCoarserSubsequence(ReadOnlySpan<AdaptiveEdgeSampling.EdgeSample> original,
            ReadOnlySpan<AdaptiveEdgeSampling.EdgeSample> candidate)
        {
            if (candidate.Length < 2 || candidate.Length >= original.Length)
                return false;

            var next = 0;
            foreach (var sample in original)
                if (sample == candidate[next] && ++next == candidate.Length)
                    return true;
            return false;
        }
    }
}
