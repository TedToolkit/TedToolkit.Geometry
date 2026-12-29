// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-step/src/assembly/exterior_voids.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;
using FacetPoint = (ulong X, ulong Y, ulong Z);

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private readonly record struct ExteriorTriangle(FacetPoint A, FacetPoint B, FacetPoint C)
    {
        internal static ExteriorTriangle From(Coordinate3[] points)
        {
            var keys = Array.ConvertAll<Coordinate3, FacetPoint>(points, point => (Bits(point.X), Bits(point.Y), Bits(point.Z)));
            Array.Sort(keys);
            return new(keys[0], keys[1], keys[2]);

            static ulong Bits(double value) => value == 0 ? 0 : BitConverter.DoubleToUInt64Bits(value);
        }

        internal (FacetPoint, FacetPoint)[] Edges() => [(A, B), (A, C), (B, C)];
    }

    private List<StepFaceDefinition>? ReadExteriorVoidFacets(StepFaceDefinition[][] shells, StepFaceTopology topology)
    {
        if (shells.Length < 2 || shells[0].Length == 0)
            return null;

        var outerBounds = Bounds3d.Empty;
        var facets = new List<StepFaceDefinition>();
        var seen = new HashSet<ExteriorTriangle>();
        foreach (var face in shells[0])
        {
            if (ReadFacetPoints(face, topology) is not { } points)
                return null;
            foreach (var point in points)
                outerBounds = outerBounds.Include(new(point.X, point.Y, point.Z));
            if (seen.Add(ExteriorTriangle.From(points)))
                facets.Add(face);
        }

        var tolerance = DistanceToleranceMillimeters;
        var lo = outerBounds.Min;
        var hi = outerBounds.Max;
        var doubled = new List<(ExteriorTriangle Key, StepFaceDefinition Face)>[shells.Length - 1];
        var exterior = new Stack<int>();
        for (var shell = 0; shell < doubled.Length; shell++)
        {
            var distinct = doubled[shell] = [];
            var copies = new Dictionary<ExteriorTriangle, int>();
            var extendsOutside = false;
            foreach (var face in shells[shell + 1])
            {
                if (ReadFacetPoints(face, topology) is not { } points)
                    return null;
                extendsOutside |= points.Any(point => Outside(point.X, lo.X, hi.X) || Outside(point.Y, lo.Y, hi.Y) ||
                    Outside(point.Z, lo.Z, hi.Z));
                var key = ExteriorTriangle.From(points);
                var count = copies.GetValueOrDefault(key);
                copies[key] = count + 1;
                if (count == 0)
                    distinct.Add((key, face));
            }
            if (copies.Values.Any(count => count != 2))
                return null;
            if (extendsOutside)
                exterior.Push(shell);
        }
        if (exterior.Count == 0)
            return null;

        var incident = new Dictionary<(FacetPoint, FacetPoint), List<int>>();
        for (var shell = 0; shell < doubled.Length; shell++)
            foreach (var (key, _) in doubled[shell])
                foreach (var edge in key.Edges())
                {
                    if (!incident.TryGetValue(edge, out var uses))
                        incident.Add(edge, uses = []);
                    uses.Add(shell);
                }
        var selected = new bool[doubled.Length];
        while (exterior.TryPop(out var shell))
        {
            if (selected[shell])
                continue;
            selected[shell] = true;
            foreach (var (key, _) in doubled[shell])
                foreach (var edge in key.Edges())
                    if (incident.Remove(edge, out var uses))
                        foreach (var neighbor in uses)
                            exterior.Push(neighbor);
        }

        for (var shell = 0; shell < doubled.Length; shell++)
            if (selected[shell])
                foreach (var (key, face) in doubled[shell])
                    if (seen.Add(key))
                        facets.Add(face);
        return facets.Count <= MaxShells ? facets : null;

        bool Outside(double value, double minimum, double maximum) =>
            value + tolerance < minimum - tolerance || value - tolerance > maximum + tolerance;
    }

    private Coordinate3[]? ReadFacetPoints(StepFaceDefinition face, StepFaceTopology topology)
    {
        if (face.Bounds.Vertices.Count != 0 || face.Bounds.Edges is not [[var a, var b, var c]])
            return null;
        var points = new Coordinate3[3];
        FaceBoundaryUse[] uses = [a, b, c];
        for (var i = 0; i < uses.Length; i++)
        {
            var use = uses[i];
            var edge = topology.Edges[use.Edge];
            if (edge.Curve is not SegmentRecord || (use.IsReversed ? edge.EndVertex : edge.StartVertex) is not { } start)
                return null;
            points[i] = topology.Vertex(start).Point;
        }
        if (points[0] == points[1] || points[1] == points[2] || points[2] == points[0])
            return null;
        try
        {
            var tolerance = GetFaceTolerance(face.Id);
            var support = face.ImplicitPlane ? InferFacePlane(face.Id, face.Bounds, topology) :
                CanonicalFaceSupport(face.SupportId, ReadFaceSupport(face.SupportId, tolerance), face.Bounds, topology, tolerance).Surface;
            return support is PlanarSurface3d ? points : null;
        }
        catch (Exception error) when (IsImportFailure(error))
        {
            // The ordinary import reports support failures and runs its existing recovery.
            return null;
        }
    }

    private BrepRecord AssembleExteriorVoidFacets(ulong id, List<StepFaceDefinition> facets, StepFaceTopology source,
        StepImportTrace? trace)
    {
        var topology = new StepFaceTopology(this);
        var faces = new List<FaceRecord>(facets.Count);
        var loops = new List<LoopRecord>(facets.Count);
        var shells = ImmutableArray.CreateBuilder<ShellRecord>(facets.Count);
        foreach (var facet in facets)
        {
            var isolated = topology.DetachFacet(facet, source);
            var prepared = PrepareRetainedFaces([isolated], topology, facet.Id);
            shells.Add(AppendShell(facet.Id, declaredClosed: false, prepared, topology, faces, loops, trace, out _));
            trace?.FaceOrigins.Add(facet.Id);
        }
        if (trace is not null)
        {
            trace.WasReadAsSheets = true;
            trace.RecoveredExteriorVoidFacets = true;
        }
        return topology.Build(id, [.. loops], [.. faces], shells.MoveToImmutable(), CreateModelRegions(new bool[facets.Count]), trace);
    }

    private sealed partial class StepFaceTopology
    {
        internal StepFaceDefinition DetachFacet(StepFaceDefinition face, StepFaceTopology source)
        {
            var vertices = new Dictionary<int, int>(3);
            var uses = new FaceBoundaryUse[3];
            var boundary = face.Bounds.Edges[0];
            for (var i = 0; i < boundary.Length; i++)
            {
                var use = boundary[i];
                var edge = source.Edges[use.Edge];
                uses[i] = use with { Edge = Edges.Count };
                AddEdge(edge with { StartVertex = CopyVertex(edge.StartVertex!.Value), EndVertex = CopyVertex(edge.EndVertex!.Value) });
            }
            return face with { Bounds = face.Bounds with { Edges = [uses] } };

            int CopyVertex(int vertex)
            {
                if (vertices.TryGetValue(vertex, out var index))
                    return index;
                index = _vertices.Count;
                _vertices.Add(source.Vertex(vertex));
                vertices.Add(vertex, index);
                return index;
            }
        }
    }
}
