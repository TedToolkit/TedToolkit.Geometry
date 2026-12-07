// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/form_subdivision.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

public static partial class CatmullClarkSubdivision3d
{
    private sealed record SubdivisionTopology(SubdivisionEdge[] Edges, ImmutableArray<int>[] Incident,
        Dictionary<(int Start, int End), int> Lookup, int CornerCount);

    private static bool TryBuildTopology(int vertexCount, ReadOnlySpan<ImmutableArray<int>> faces,
        [NotNullWhen(true)] out SubdivisionTopology? result)
    {
        result = null;
        if (faces.Length is < 1 or > MaximumStepFaces || vertexCount + faces.Length >= MaximumStepControls)
            return false;
        var edgeLimit = MaximumStepControls - vertexCount - faces.Length;
        var edgeMap = new Dictionary<(int Start, int End), int>();
        var edges = new List<SubdivisionEdge>();
        var directions = new List<bool>();
        var seenFaces = new HashSet<ImmutableArray<int>>(FaceSetComparer.Instance);
        var cornerCount = 0;
        for (var f = 0; f < faces.Length; f++)
        {
            var face = faces[f];
            if (face.IsDefault || face.Length is < 3 or > 32 || !RegisterFace(face, vertexCount, seenFaces))
                return false;
            cornerCount += face.Length;
            for (var j = 0; j < face.Length; j++)
            {
                var a = face[j];
                var b = face[(j + 1) % face.Length];
                var key = new CageEdge(a, b).Key;
                if (edgeMap.TryGetValue(key, out var index))
                {
                    var existing = edges[index];
                    if (existing.SecondFace is not null || directions[index] == (a < b))
                        return false;
                    edges[index] = existing with { SecondFace = f };
                }
                else
                {
                    if (edges.Count >= edgeLimit)
                        return false;
                    edgeMap.Add(key, edges.Count);
                    edges.Add(new(new(key.Start, key.End), f, null));
                    directions.Add(a < b);
                }
            }
        }
        var rows = new List<int>?[vertexCount];
        for (var i = 0; i < edges.Count; i++)
        {
            var edge = edges[i];
            var start = rows[edge.Vertices.Start] ??= [];
            var end = rows[edge.Vertices.End] ??= [];
            if (start.Count == 65 || end.Count == 65)
                return false;
            start.Add(i);
            end.Add(i);
        }
        var incidence = new ImmutableArray<int>[vertexCount];
        Span<int> faceIds = stackalloc int[65];
        Span<int> parents = stackalloc int[65];
        for (var i = 0; i < rows.Length; i++)
        {
            if (rows[i] is not { } row || !HasConnectedFan(row, edges, faceIds, parents))
                return false;
            incidence[i] = ImmutableCollectionsMarshal.AsImmutableArray(row.ToArray());
        }
        result = new(edges.ToArray(), incidence, edgeMap, cornerCount);
        return true;
    }

    private static bool RegisterFace(ImmutableArray<int> face, int vertexCount, HashSet<ImmutableArray<int>> seen)
    {
        var sorted = face.ToArray();
        Array.Sort(sorted);
        if (sorted[0] < 0 || sorted[^1] >= vertexCount)
            return false;
        for (var i = 1; i < sorted.Length; i++)
            if (sorted[i] == sorted[i - 1])
                return false;
        return seen.Add(ImmutableCollectionsMarshal.AsImmutableArray(sorted));
    }

    private static bool HasConnectedFan(List<int> row, List<SubdivisionEdge> edges, Span<int> faceIds, Span<int> parents)
    {
        var faces = 0;
        var openEdges = 0;
        foreach (var id in row)
        {
            var edge = edges[id];
            var a = IndexOfFace(faceIds, parents, ref faces, edge.FirstFace);
            if (a < 0)
                return false;
            if (edge.SecondFace is { } second)
            {
                var b = IndexOfFace(faceIds, parents, ref faces, second);
                if (b < 0)
                    return false;
                parents[FindRoot(parents, a)] = FindRoot(parents, b);
            }
            else
                openEdges++;
        }
        if (openEdges is not (0 or 2))
            return false;
        var root = FindRoot(parents, 0);
        for (var i = 1; i < faces; i++)
            if (FindRoot(parents, i) != root)
                return false;
        return true;
    }

    private static int IndexOfFace(Span<int> faceIds, Span<int> parents, ref int count, int face)
    {
        var existing = faceIds[..count].IndexOf(face);
        if (existing >= 0)
            return existing;
        if (count == 64)
            return -1;
        faceIds[count] = face;
        parents[count] = count;
        return count++;
    }

    private static int FindRoot(Span<int> parents, int index)
    {
        while (parents[index] != index)
        {
            parents[index] = parents[parents[index]];
            index = parents[index];
        }
        return index;
    }

    private static bool ValidateSuppliedIncidence(ReadOnlySpan<SubdivisionEdge> edges, ReadOnlySpan<ImmutableArray<int>> incidence,
        SubdivisionTopology topology)
    {
        if (edges.Length != topology.Edges.Length)
            return false;
        var seen = new bool[edges.Length];
        foreach (var edge in edges)
        {
            var (start, end) = edge.Vertices;
            if (start >= end || !IsSharpness(edge.Sharpness) || !topology.Lookup.TryGetValue((start, end), out var index) || seen[index])
                return false;
            var actual = topology.Edges[index];
            if (edge.FirstFace != actual.FirstFace || edge.SecondFace != actual.SecondFace)
                return false;
            seen[index] = true;
        }
        for (var i = 0; i < incidence.Length; i++)
        {
            if (incidence[i].IsDefault || incidence[i].Length != topology.Incident[i].Length)
                return false;
            var row = incidence[i].AsSpan();
            for (var j = 0; j < row.Length; j++)
            {
                var index = row[j];
                if ((uint)index >= (uint)edges.Length || row[..j].Contains(index))
                    return false;
                var vertices = edges[index].Vertices;
                if (vertices.Start != i && vertices.End != i)
                    return false;
            }
        }
        return true;
    }

    private sealed class FaceSetComparer : IEqualityComparer<ImmutableArray<int>>
    {
        internal static readonly FaceSetComparer Instance = new();

        public bool Equals(ImmutableArray<int> a, ImmutableArray<int> b) => a.AsSpan().SequenceEqual(b.AsSpan());

        public int GetHashCode(ImmutableArray<int> value)
        {
            var hash = new HashCode();
            foreach (var index in value)
                hash.Add(index);
            return hash.ToHashCode();
        }
    }
}
