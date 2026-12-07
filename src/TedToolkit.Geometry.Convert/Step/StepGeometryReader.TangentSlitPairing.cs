// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts pair_slit_edges in solidcore-step/src/assembly.rs.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private void PairTangentSlitEdges(StepFaceTopology topology, StepFaceDefinition[][] faces,
        IReadOnlyList<StepShellDefinition> shells)
    {
        var occurrences = new List<TangentSlitUse>?[topology.Edges.Count];
        for (var shell = 0; shell < faces.Length; shell++)
        for (var face = 0; face < faces[shell].Length; face++)
        foreach (var loop in faces[shell][face].Bounds.Edges)
        for (var position = 0; position < loop.Length; position++)
            (occurrences[loop[position].Edge] ??= []).Add(new(shell, face, loop, position));

        var touched = new HashSet<int>();
        var pairs = new List<(TangentSlitUse Neighbor, TangentSlitUse InSlit, int SharedEdge, int SlitEdge)>();
        for (var shell = 0; shell < faces.Length; shell++)
        {
            if (!shells[shell].IsClosed)
                continue;
            for (var face = 0; face < faces[shell].Length; face++)
            {
                var bounds = faces[shell][face].Bounds;
                if (bounds.Edges.Count < 2)
                    continue;
                for (var index = bounds.HasOuterEdge ? 1 : 0; index < bounds.Edges.Count; index++)
                {
                    var loop = bounds.Edges[index];
                    if (loop.Length != 2)
                        continue;
                    var retained = loop[0].Edge < loop[1].Edge ? 0 : 1;
                    var a = loop[retained];
                    var b = loop[1 - retained];
                    if (a.Edge == b.Edge || a.IsReversed == b.IsReversed || touched.Contains(a.Edge) || touched.Contains(b.Edge) ||
                        !TryExternal(occurrences[a.Edge], loop, shell, face, out var otherA) ||
                        !TryExternal(occurrences[b.Edge], loop, shell, face, out var otherB) || otherA.Face == otherB.Face ||
                        !ArePairedSlitLines(a, b, topology))
                        continue;

                    touched.Add(a.Edge);
                    touched.Add(b.Edge);
                    pairs.Add((otherB, new(shell, face, loop, retained), a.Edge, b.Edge));
                }
            }
        }

        foreach (var pair in pairs)
        {
            // The line and its intrinsic parameters agree, so the external occurrence keeps its
            // authored orientation and pcurve source. The other edge becomes a private retrace.
            pair.Neighbor.ReplaceEdge(pair.SharedEdge);
            pair.InSlit.ReplaceEdge(pair.SlitEdge);
        }

        static bool TryExternal(List<TangentSlitUse>? uses, FaceBoundaryUse[] loop, int shell, int face, out TangentSlitUse other)
        {
            other = default;
            if (uses is not [var first, var last])
                return false;
            other = ReferenceEquals(first.Loop, loop) ? last : first;
            return other.Shell == shell && other.Face != face;
        }
    }

    private bool ArePairedSlitLines(FaceBoundaryUse a, FaceBoundaryUse b, StepFaceTopology topology)
    {
        var first = topology.Edges[a.Edge];
        var second = topology.Edges[b.Edge];
        if (first.StartVertex is not { } start || first.EndVertex is not { } end || start == end ||
            second.StartVertex != start || second.EndVertex != end || first.Start != second.Start || first.End != second.End ||
            first.Tolerance != second.Tolerance || first.Curve is not SegmentRecord segment || second.Curve != segment ||
            a.SourceEdge is not { } sourceA || b.SourceEdge is not { } sourceB)
            return false;

        var line = ReadEdge(sourceA).LineForm;
        return line is not null && line == ReadEdge(sourceB).LineForm;
    }

    private readonly record struct TangentSlitUse(int Shell, int Face, FaceBoundaryUse[] Loop, int Position)
    {
        internal void ReplaceEdge(int edge) => Loop[Position] = Loop[Position] with { Edge = edge };
    }
}
