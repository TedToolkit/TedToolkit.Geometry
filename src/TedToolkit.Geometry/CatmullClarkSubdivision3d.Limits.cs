// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses SolidCore's geom/form_subdivision.rs limit masks and the caller's local-fan algorithm.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public static partial class CatmullClarkSubdivision3d
{
    /// <summary>Evaluates the limit positions of the original controls of a quad cage.</summary>
    public static bool TryEvaluateLimitVertices(FormControlCage3d cage, out Point3d[] limits,
        ReadOnlySpan<SubdivisionCrease> creases = default, ReadOnlySpan<double> cornerSharpness = default)
    {
        ArgumentNullException.ThrowIfNull(cage);
        return TryEvaluateLimitVertices(cage.Controls, ReadFaces(cage), out limits, creases, cornerSharpness);
    }

    /// <summary>Evaluates limit positions using exact smooth and sharp masks and local refinement for finite creases.</summary>
    /// <param name="controls">The finite control positions.</param>
    /// <param name="faces">The consistently oriented quad cycles.</param>
    /// <param name="limits">One limit for each input control, or an empty array on failure.</param>
    /// <param name="creases">The optional authored edge creases.</param>
    /// <param name="cornerSharpness">One sharpness per input control, or empty for smooth corners.</param>
    /// <returns>True when the mesh is a valid quad mesh and every finite-crease fan converges within the local budget.</returns>
    public static bool TryEvaluateLimitVertices(ReadOnlySpan<Point3d> controls, ReadOnlySpan<ImmutableArray<int>> faces,
        out Point3d[] limits, ReadOnlySpan<SubdivisionCrease> creases = default, ReadOnlySpan<double> cornerSharpness = default)
    {
        limits = [];
        if ((!cornerSharpness.IsEmpty && cornerSharpness.Length != controls.Length) ||
            !ValidateControls(controls, cornerSharpness) || !TryBuildTopology(controls.Length, faces, out var topology) ||
            !ApplyCreases(topology, creases))
            return false;
        foreach (var face in faces)
            if (face.Length != 4)
                return false;

        var result = new Point3d[controls.Length];
        Span<int> faceIds = stackalloc int[64];
        Span<Point3d> radial = stackalloc Point3d[65];
        Span<Point3d> diagonals = stackalloc Point3d[64];
        Span<Point3d> permanent = stackalloc Point3d[2];
        for (var vertex = 0; vertex < controls.Length; vertex++)
        {
            var corner = cornerSharpness.IsEmpty ? 0 : cornerSharpness[vertex];
            var incident = topology.Incident[vertex];
            var hasFinite = corner is > 0 and < 10;
            var sharpEdges = 0;
            var faceCount = 0;
            for (var j = 0; j < incident.Length; j++)
            {
                var edge = topology.Edges[incident[j]];
                var other = edge.Vertices.Start == vertex ? edge.Vertices.End : edge.Vertices.Start;
                radial[j] = controls[other];
                AddFace(faceIds, ref faceCount, edge.FirstFace);
                if (edge.SecondFace is { } second)
                    AddFace(faceIds, ref faceCount, second);
                var sharpness = edge.SecondFace is null ? 10 : edge.Sharpness;
                if (sharpness <= 0)
                    continue;
                if (sharpness == 10 && sharpEdges < permanent.Length)
                    permanent[sharpEdges] = radial[j];
                sharpEdges++;
                hasFinite |= sharpness < 10;
            }

            var point = controls[vertex];
            if (hasFinite || sharpEdges == 1)
            {
                faceIds[..faceCount].Sort();
                var localFaces = new ImmutableArray<int>[faceCount];
                for (var i = 0; i < localFaces.Length; i++)
                    localFaces[i] = faces[faceIds[i]];
                var localCreases = new List<SubdivisionCrease>();
                foreach (var id in incident)
                {
                    var edge = topology.Edges[id];
                    if (edge.Sharpness > 0)
                        localCreases.Add(new(edge.Vertices, edge.Sharpness));
                }
                if (!TryEvaluateLocalLimit(controls, localFaces, localCreases, vertex, corner, out result[vertex]))
                    return false;
            }
            else if (corner == 10 || sharpEdges >= 3)
                result[vertex] = point;
            else if (sharpEdges == 2)
                result[vertex] = GetCreaseLimit(point, permanent[0], permanent[1]);
            else
            {
                faceIds[..faceCount].Sort();
                for (var i = 0; i < faceCount; i++)
                {
                    var face = faces[faceIds[i]];
                    diagonals[i] = controls[face[(face.IndexOf(vertex) + 2) % 4]];
                }
                if (!TryGetSmoothLimit(point, radial[..incident.Length], diagonals[..faceCount], out result[vertex]))
                    return false;
            }
            if (!result[vertex].IsFinite)
                return false;
        }
        limits = result;
        return true;
    }

    private static bool TryEvaluateLocalLimit(ReadOnlySpan<Point3d> points, IReadOnlyList<ImmutableArray<int>> selected,
        IReadOnlyList<SubdivisionCrease> creases, int vertex, double corner, out Point3d limit)
    {
        limit = default;
        if (!TryExtractFan(points, selected, creases, vertex, corner, out var fan))
            return false;
        var previous = fan.Controls[fan.Center];
        for (var i = 0; i < 96; i++)
        {
            if (!TryRefine(fan.Controls, fan.Faces, out var next, fan.Creases, fan.Corners))
                return false;
            var point = next.Controls[fan.Center];
            if (i > 12 && HasLimitConverged(point, previous))
            {
                limit = point;
                return true;
            }
            var adjacent = new List<ImmutableArray<int>>();
            foreach (var face in next.Faces)
                if (face.Contains(fan.Center))
                    adjacent.Add(face);
            if (!TryExtractFan(next.Controls.AsSpan(), adjacent, next.Creases, fan.Center, next.CornerSharpness[fan.Center], out fan))
                return false;
            previous = point;
        }
        return false;
    }

    private static bool TryExtractFan(ReadOnlySpan<Point3d> points, IReadOnlyList<ImmutableArray<int>> faces,
        IReadOnlyList<SubdivisionCrease> creases, int center, double corner, out LimitFan fan)
    {
        fan = default;
        var indices = new SortedSet<int>();
        foreach (var face in faces)
            foreach (var vertex in face)
                indices.Add(vertex);
        if (indices.Count is < 1 or > 256)
            return false;
        var remap = new Dictionary<int, int>();
        var controls = new Point3d[indices.Count];
        foreach (var index in indices)
        {
            controls[remap.Count] = points[index];
            remap.Add(index, remap.Count);
        }
        var mappedFaces = new ImmutableArray<int>[faces.Count];
        for (var i = 0; i < mappedFaces.Length; i++)
        {
            var source = faces[i];
            mappedFaces[i] = [remap[source[0]], remap[source[1]], remap[source[2]], remap[source[3]]];
        }
        var mappedCreases = new List<SubdivisionCrease>();
        foreach (var crease in creases)
            if (crease.Vertices.Start == center || crease.Vertices.End == center)
                mappedCreases.Add(new(new(remap[crease.Vertices.Start], remap[crease.Vertices.End]), crease.Sharpness));
        var corners = new double[controls.Length];
        var newCenter = remap[center];
        corners[newCenter] = corner;
        fan = new(controls, mappedFaces, mappedCreases.ToArray(), corners, newCenter);
        return true;
    }

    private readonly record struct LimitFan(Point3d[] Controls, ImmutableArray<int>[] Faces, SubdivisionCrease[] Creases,
        double[] Corners, int Center);
}
