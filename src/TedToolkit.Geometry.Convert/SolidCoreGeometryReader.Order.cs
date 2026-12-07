// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-record/src/brep/topology.rs::check's canonical traversal.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Record.SolidCoreNativeBrepFile;

namespace TedToolkit.Geometry.Convert;

internal sealed partial class SolidCoreGeometryReader
{
    private static void ValidateNativeOrder(int vertexCount, ImmutableArray<EdgeRecord> edges, ImmutableArray<FaceRecord> faces,
        List<LoopRecord> loops, ImmutableArray<ShellRecord> shells, ImmutableArray<NativeRegion> regions)
    {
        var shellOrder = new FirstAppearance(shells.Length, "shell");
        var faceOrder = new FirstAppearance(faces.Length, "face");
        var nativeForward = new bool[faces.Length];
        foreach (var region in regions)
            foreach (var shell in region.Shells)
                if (shellOrder.Visit(shell))
                    foreach (var side in shells[shell].Faces)
                        if (faceOrder.Visit(side.Face))
                            nativeForward[side.Face] = side.IsReversed;
        shellOrder.Finish();
        faceOrder.Finish();

        var edgeOrder = new FirstAppearance(edges.Length, "edge");
        var walked = new List<EdgeUseReferenceRecord>?[edges.Length];
        for (var face = 0; face < faces.Length; face++)
        {
            var boundary = faces[face].Loops;
            Check(!boundary.IsEmpty && !loops[boundary[0]].Vertex.HasValue, "A native face requires an outer edge loop.");
            for (var loop = 0; loop < boundary.Length; loop++)
            {
                var trims = loops[boundary[loop]].Trims;
                for (var step = 0; step < trims.Length; step++)
                {
                    var position = nativeForward[face] ? step : trims.Length - 1 - step;
                    var trim = trims[position];
                    var edge = trim.Edge!.Value;
                    edgeOrder.Visit(edge);
                    (walked[edge] ??= []).Add(new(face, loop, position, trim.IsReversed));
                }
            }
        }
        foreach (var shell in shells)
            foreach (var edge in shell.WireEdges)
                edgeOrder.Visit(edge);
        edgeOrder.Finish();

        var vertexOrder = new FirstAppearance(vertexCount, "vertex");
        for (var edge = 0; edge < edges.Length; edge++)
        {
            var record = edges[edge];
            var expected = walked[edge];
            var actual = record.Uses!.Value;
            Check(actual.Length == (expected?.Count ?? 0), "The native radial cycle has the wrong number of occurrences.");
            if (expected is not null)
            {
                Check(actual[0] == expected[0], "The native radial cycle starts at the wrong occurrence.");
                var unvisited = expected.ToHashSet();
                foreach (var use in actual)
                    Check(unvisited.Remove(use), "The native radial cycle repeats or misnames an occurrence.");
            }
            vertexOrder.Visit(record.StartVertex!.Value);
            vertexOrder.Visit(record.EndVertex!.Value);
        }
        foreach (var loop in loops)
            if (loop.Vertex is int point)
                vertexOrder.Visit(point);
        foreach (var shell in shells)
            if (shell.Vertex is int point)
                vertexOrder.Visit(point);
        vertexOrder.Finish();
    }

    private sealed class FirstAppearance(int count, string entity)
    {
        private int _next;

        internal bool Visit(int index)
        {
            Check((uint)index < (uint)count, $"A native {entity} index is out of range.");
            if (index < _next)
                return false;
            Check(index == _next, $"The native {entity} table is out of canonical order.");
            _next++;
            return true;
        }

        internal void Finish() => Check(_next == count, $"The native {entity} table has unused entries.");
    }
}
