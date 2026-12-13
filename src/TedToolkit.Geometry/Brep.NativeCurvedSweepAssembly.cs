// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep/p7.rs::glue_edges_general_searching and retained sheet topology.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? AssembleNativeCurvedSweep(NativeCurvedSweepStitchSeed seed, BrepEdge[] definitions,
        out NativeSweepRadialStart?[] starts, CancellationToken cancellationToken)
    {
        starts = [];
        if (seed.Shells.ReadExteriorShells().ToArray() is not [var shell])
            return null;

        var sourceVertices = seed.Vertices;
        var vertices = new BrepVertex[sourceVertices.Length];
        var vertexMap = new Dictionary<BrepVertexId, BrepVertexId>(vertices.Length);
        for (var index = 0; index < vertices.Length; index++)
        {
            var source = sourceVertices[index];
            vertices[index] = seed.VertexDefinitions[source.Index];
            vertexMap.Add(source, new(index));
        }

        var survivors = seed.Boundary.ReadEdges();
        var edges = new BrepEdge[survivors.Length];
        var radial = new BrepEdgeUseReference[]?[survivors.Length];
        starts = new NativeSweepRadialStart?[survivors.Length];
        var sourceLoops = seed.Assembly._loops;
        var trimsByLoop = new BrepTrim?[sourceLoops.Length][];
        for (var li = 0; li < sourceLoops.Length; li++)
            trimsByLoop[li] = new BrepTrim?[sourceLoops[li].TrimCount];

        for (var index = 0; index < survivors.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = survivors[index];
            var edge = definitions[id.Index];
            var forward = seed.CarrierForward[id.Index];
            var (low, high) = seed.Boundary.ReadEdgeEnds(id);
            var carrier = edge.Curve;
            if (carrier is BSplineCurve spline && (spline.DomainStart != edge.Interval.Min || spline.DomainEnd != edge.Interval.Max))
                carrier = spline.Extract(edge.Interval);
            edges[index] = edge with
            {
                Curve = carrier,
                StartVertex = vertexMap[forward ? low : high],
                EndVertex = vertexMap[forward ? high : low],
            };
            var uses = seed.Boundary.ReadEdgeUses(id);
            var cycle = radial[index] = new BrepEdgeUseReference[uses.Length / 2];
            var inManagedOrder = seed.Boundary.IsSame(uses[0]) == forward;
            for (var pair = 0; pair < cycle.Length; pair++)
            {
                var coedge = uses[2 * pair];
                var original = seed.Coedges[coedge];
                var loopId = seed.Assembly.GetFace(original.Face).Loops[original.LoopIndex];
                var trim = sourceLoops[loopId.Index].GetTrim(original.TrimIndex);
                var chartSide = seed.Boundary.ReadFaceUse(coedge);
                var isReversed = (seed.Boundary.IsSame(coedge) != forward) ^ chartSide.IsReversed;
                var parameters = trim.ParameterCurve;
                var bounds = new ParameterInterval(parameters.DomainStart, parameters.DomainEnd);
                if (isReversed != trim.IsReversed || bounds != edge.Interval)
                {
                    var bounded = BrepCurveGeometry.ReadExactAffineSpline(parameters, bounds);
                    if (bounded is null)
                        return null;
                    parameters = (isReversed != trim.IsReversed ? bounded.Reverse() : bounded).Reparameterize(edge.Interval);
                }
                trimsByLoop[loopId.Index][original.TrimIndex] = trim with { Edge = new(index), IsReversed = isReversed, ParameterCurve = parameters };
                var occurrence = original with { IsUpper = isReversed };
                cycle[inManagedOrder ? pair : cycle.Length - 1 - pair] = occurrence;
                if (pair == 0)
                    starts[index] = new(occurrence, forward, inManagedOrder);
            }
        }

        var loops = new BrepLoop[sourceLoops.Length];
        for (var i = 0; i < loops.Length; i++)
        {
            if (trimsByLoop[i].Any(trim => !trim.HasValue))
                return null;
            loops[i] = new(trimsByLoop[i].Select(trim => trim!.Value).ToArray(), sourceLoops[i].Vertex);
        }
        return new(vertices, edges, loops, seed.Assembly._faces, [new(new(0), seed.Shells.ReadMembers(shell).ToArray())],
            [new(true, [new(0)])], radial, tolerance: Tolerance);
    }
}
