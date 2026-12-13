// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Retains the increasing interval of the surviving line in topology/brep/p7.rs::glue_edges_general_searching.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? ReadBoxSweepLineCarriers(BoxSweepStageOrder stage, IReadOnlyDictionary<BrepVertexId, BrepVertexId> vertices,
        IReadOnlyDictionary<BrepEdgeId, BrepEdgeId> edges, CancellationToken cancellationToken)
    {
        var finalEdges = (BrepEdge[])_edges.Clone();
        var reversed = new bool[_edges.Length];
        foreach (var (from, to) in edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var raw = stage.SplitBody.GetEdge(from);
            if (raw.Curve.DomainStart != 0 || raw.Curve.DomainEnd != 1)
                return null;
            var ends = stage.Boundary.ReadEdgeEnds(from);
            var a = vertices[ends.Start];
            var b = vertices[ends.End];
            var start = GetVertex(a).Point;
            var end = GetVertex(b).Point;
            var low = raw.Curve.Evaluate(raw.Interval.Min);
            var high = raw.Curve.Evaluate(raw.Interval.Max);
            var same = low == start && high == end;
            if (!same && (high != start || low != end))
                return null;

            var zero = raw.Curve.Evaluate(0);
            var one = raw.Curve.Evaluate(1);
            var carrier = same ? new LineSegment3d(zero, one) : new LineSegment3d(one, zero);
            var interval = same ? raw.Interval : new(1 - raw.Interval.Max, 1 - raw.Interval.Min);
            var held = finalEdges[to.Index];
            reversed[to.Index] = held.StartVertex != a;
            finalEdges[to.Index] = new(carrier, interval, a, b)
            {
                Tolerance = held.Tolerance,
                MassAttribute = held.MassAttribute,
            };
        }

        var finalLoops = (BrepLoop[])_loops.Clone();
        foreach (var face in _faces)
        {
            var plane = face.Plane;
            if (plane is null && !TryReadBoxSweepPlane(face.Surface, out plane))
                return null;
            foreach (var loopId in face.Loops)
            {
                var loop = _loops[loopId.Index];
                var trims = new BrepTrim[loop.TrimCount];
                for (var i = 0; i < trims.Length; i++)
                {
                    var trim = loop.GetTrim(i);
                    if (trim.Edge is not { } edgeId)
                        return null;
                    var edge = finalEdges[edgeId.Index];
                    var (low, high) = (edge.Interval.Min, edge.Interval.Max);
                    var u = plane.GetParameters(edge.Curve.Evaluate(low));
                    var v = plane.GetParameters(edge.Curve.Evaluate(high));
                    trims[i] = trim with { IsReversed = trim.IsReversed ^ reversed[edgeId.Index],
                        ParameterCurve = new BSplineCurve2d(1, [u, v], [low, low, high, high]) };
                }
                finalLoops[loopId.Index] = new(trims, loop.Vertex);
            }
        }
        var radial = new BrepEdgeUseReference[]?[_edges.Length];
        for (var index = 0; index < radial.Length; index++)
        {
            var old = GetRadialEdgeUses(new(index));
            var cycle = radial[index] = new BrepEdgeUseReference[old.Length];
            for (var i = 0; i < old.Length; i++)
                cycle[i] = reversed[index] ? old[old.Length - 1 - i] with { IsUpper = !old[old.Length - 1 - i].IsUpper } : old[i];
        }
        return new Brep(_vertices, finalEdges, finalLoops, _faces, _shells, _regions, radial, tolerance: Tolerance)
            .ReanchorAuthoredRadialUses(cancellationToken);
    }
}
