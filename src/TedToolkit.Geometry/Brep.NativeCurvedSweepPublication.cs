// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts sweep/topology_sweep/engine.rs and topology/brep/p3.rs::orient_body.

using static TedToolkit.Geometry.BrepStitcher;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? ApplyNativeCurvedSweepPublication(BrepFaceId[] faceOrder, NativeSweepRadialStart?[] starts,
        IReadOnlyList<BrepTranslatedEdgeSheet> walls, CancellationToken cancellationToken)
    {
        var radial = new BrepEdgeUseReference[]?[_edges.Length];
        for (var index = 0; index < radial.Length; index++)
            radial[index] = GetRadialEdgeUses(new(index)).ToArray();
        var initialReversed = _faces.Select(face => face.FirstSideIsReversed).ToArray();
        if (initialReversed.Any(reverse => reverse))
            return null;
        if (!TryReadSweepChartSwaps(faceOrder, initialReversed, out var swaps, cancellationToken))
            swaps = [];
        var swapSet = swaps.ToHashSet();
        var oriented = swaps.Length == 0 ? this : FlipFaces(this, swaps);
        var faces = (BrepFace[])oriented._faces.Clone();
        var loops = (BrepLoop[])oriented._loops.Clone();
        var positions = new int[loops.Length][];
        var firstWall = faces.Length - walls.Count;
        for (var fi = 0; fi < faces.Length; fi++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var faceId = new BrepFaceId(fi);
            var swapped = swapSet.Contains(faceId);
            var face = faces[fi];
            for (var li = 0; li < face.Loops.Length; li++)
            {
                var loopId = face.Loops[li];
                var loop = loops[loopId.Index];
                var head = 0;
                if (fi >= firstWall)
                {
                    var wall = walls[fi - firstWall];
                    var wallLoop = wall.Sheet.GetLoop(wall.Sheet.GetFace(new(0)).Loops[li]);
                    while (head < wallLoop.TrimCount && wallLoop.GetTrim(head).Edge != wall.SourceBoundary)
                        head++;
                    if (head == wallLoop.TrimCount)
                        return null;
                }
                var count = loop.TrimCount;
                var anchor = swapped ? count - 1 - head : head;
                var trims = new BrepTrim[count];
                var indices = positions[loopId.Index] = new int[count];
                for (var i = 0; i < count; i++)
                {
                    var slot = (i + anchor) % count;
                    var trim = loop.GetTrim(slot);
                    if (trim.ParameterCurve is BSplineCurve spline && spline.ControlPoints.ToArray().All(point => point.Z == 0) &&
                        spline.Weights.ToArray().All(weight => weight == 1))
                    {
                        var points = Array.ConvertAll(spline.ControlPoints.ToArray(), point => new Point2d(point.X, point.Y));
                        trim = trim with { ParameterCurve = new BSplineCurve2d(spline.Degree, points, spline.Knots) };
                    }
                    trims[i] = trim;
                    indices[swapped ? count - 1 - slot : slot] = i;
                }
                loops[loopId.Index] = new(trims, loop.Vertex);
            }
            faces[fi] = face.WithLoops(face.Loops.ToArray(), firstSideIsReversed: false);
        }

        for (var edge = 0; edge < radial.Length; edge++)
        {
            var cycle = radial[edge]!;
            for (var i = 0; i < cycle.Length; i++)
                cycle[i] = RemapOccurrence(cycle[i]);
            if (starts[edge] is { } start)
                starts[edge] = start with { Occurrence = RemapOccurrence(start.Occurrence) };
        }
        return new Brep(_vertices, _edges, loops, faces, oriented._shells, _regions, radial, tolerance: Tolerance)
            .ReanchorAuthoredRadialUses(cancellationToken).WithSweepRecordOrder(faceOrder).WithNativeSweepRadialStarts(starts);

        BrepEdgeUseReference RemapOccurrence(BrepEdgeUseReference use)
        {
            var loop = faces[use.Face.Index].Loops[use.LoopIndex];
            return use with { TrimIndex = positions[loop.Index][use.TrimIndex], IsUpper = use.IsUpper ^ swapSet.Contains(use.Face) };
        }
    }
}
