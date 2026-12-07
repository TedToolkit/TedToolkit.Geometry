// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/form_subdivision.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

/// <summary>A subdivision edge with its oriented-face ownership and authored sharpness.</summary>
/// <param name="Vertices">The two control indices in increasing order.</param>
/// <param name="FirstFace">The first incident face in face traversal order.</param>
/// <param name="SecondFace">The second incident face, or null at an open boundary.</param>
/// <param name="Sharpness">The authored value from zero through ten.</param>
public readonly record struct SubdivisionEdge(CageEdge Vertices, int FirstFace, int? SecondFace, double Sharpness = 0);

/// <summary>An authored crease for an undirected edge.</summary>
/// <param name="Vertices">The two control indices, in either order.</param>
/// <param name="Sharpness">The crease sharpness from zero through ten.</param>
public readonly record struct SubdivisionCrease(CageEdge Vertices, double Sharpness);

/// <summary>The geometry and decayed constraints produced by one Catmull–Clark step.</summary>
/// <param name="Controls">The updated old vertices, then edge points, then face points.</param>
/// <param name="Faces">The oriented child quads, ordered by parent face and then corner.</param>
/// <param name="Creases">The propagated child edge sharpnesses.</param>
/// <param name="CornerSharpness">The decayed corner constraint on each output control.</param>
public sealed record CatmullClarkRefinement(ImmutableArray<Point3d> Controls, ImmutableArray<ImmutableArray<int>> Faces,
    ImmutableArray<SubdivisionCrease> Creases, ImmutableArray<double> CornerSharpness);

/// <summary>Evaluates Catmull–Clark subdivision coordinates and constructs indexed child quads.</summary>
public static partial class CatmullClarkSubdivision3d
{
    /// <summary>The maximum number of output vertices in one step.</summary>
    public const int MaximumStepControls = 600_000;
    /// <summary>The maximum number of faces in a step's input mesh.</summary>
    public const int MaximumStepFaces = 500_000;

    /// <summary>Evaluates one subdivision step using caller-owned edge order and vertex reduction order.</summary>
    /// <param name="controls">Finite control positions.</param>
    /// <param name="faces">Oriented face cycles with three through 32 corners each.</param>
    /// <param name="edges">Edges with canonical endpoints and ownership in face traversal order.</param>
    /// <param name="incidentEdges">One ordered incidence row per vertex, containing indices into <paramref name="edges"/>.</param>
    /// <param name="cornerSharpness">One sharpness from zero through ten per vertex.</param>
    /// <param name="refined">The refined positions in vertex, edge, and face order, or an empty array on failure.</param>
    public static bool TryEvaluateStep(ReadOnlySpan<Point3d> controls, ReadOnlySpan<ImmutableArray<int>> faces,
        ReadOnlySpan<SubdivisionEdge> edges, ReadOnlySpan<ImmutableArray<int>> incidentEdges, ReadOnlySpan<double> cornerSharpness,
        out Point3d[] refined)
    {
        refined = [];
        if (cornerSharpness.Length != controls.Length || incidentEdges.Length != controls.Length ||
            !ValidateControls(controls, cornerSharpness) || !TryBuildTopology(controls.Length, faces, out var topology) ||
            !ValidateSuppliedIncidence(edges, incidentEdges, topology))
            return false;
        return TryCalculateStep(controls, faces, edges, incidentEdges, cornerSharpness, out refined);
    }

    /// <summary>Refines an indexed polygon mesh using first-encounter edge order.</summary>
    /// <param name="controls">Finite control positions.</param>
    /// <param name="faces">Oriented face cycles with three through 32 corners each.</param>
    /// <param name="refinement">The resulting oriented quad mesh and its constraints on success.</param>
    /// <param name="creases">Optional sharpnesses for distinct existing edges.</param>
    /// <param name="cornerSharpness">One sharpness per control, or empty for all smooth corners.</param>
    public static bool TryRefine(ReadOnlySpan<Point3d> controls, ReadOnlySpan<ImmutableArray<int>> faces,
        [NotNullWhen(true)] out CatmullClarkRefinement? refinement, ReadOnlySpan<SubdivisionCrease> creases = default,
        ReadOnlySpan<double> cornerSharpness = default)
    {
        refinement = null;
        if ((!cornerSharpness.IsEmpty && cornerSharpness.Length != controls.Length) ||
            !ValidateControls(controls, cornerSharpness) || !TryBuildTopology(controls.Length, faces, out var topology) ||
            topology.CornerCount > MaximumStepFaces)
            return false;
        if (!ApplyCreases(topology, creases))
            return false;
        var edges = topology.Edges;
        if (!TryCalculateStep(controls, faces, edges, topology.Incident, cornerSharpness, out var refined))
            return false;
        var quadFaces = ImmutableArray.CreateBuilder<ImmutableArray<int>>(topology.CornerCount);
        var faceStart = controls.Length + edges.Length;
        for (var face = 0; face < faces.Length; face++)
        {
            var polygon = faces[face];
            var last = polygon[^1];
            var previousEdge = topology.Lookup[new CageEdge(last, polygon[0]).Key];
            for (var i = 0; i < polygon.Length; i++)
            {
                var current = polygon[i];
                var next = polygon[(i + 1) % polygon.Length];
                var currentEdge = topology.Lookup[new CageEdge(current, next).Key];
                quadFaces.Add([current, controls.Length + currentEdge, faceStart + face, controls.Length + previousEdge]);
                previousEdge = currentEdge;
            }
        }
        var childCreases = ImmutableArray.CreateBuilder<SubdivisionCrease>();
        for (var i = 0; i < edges.Length; i++)
        {
            var edge = edges[i];
            var sharpness = DecaySharpness(edge.Sharpness);
            if (sharpness <= 0)
                continue;
            var index = controls.Length + i;
            childCreases.Add(new(new(edge.Vertices.Start, index), sharpness));
            childCreases.Add(new(new(edge.Vertices.End, index), sharpness));
        }
        var corners = new double[refined.Length];
        for (var i = 0; i < cornerSharpness.Length; i++)
            corners[i] = DecaySharpness(cornerSharpness[i]);
        refinement = new(ImmutableCollectionsMarshal.AsImmutableArray(refined), quadFaces.MoveToImmutable(),
            childCreases.ToImmutable(), ImmutableCollectionsMarshal.AsImmutableArray(corners));
        return true;
    }

    /// <summary>Refines a quad cage and leaves its original controls and face slots intact.</summary>
    public static bool TryRefine(FormControlCage3d cage, [NotNullWhen(true)] out CatmullClarkRefinement? refinement,
        ReadOnlySpan<SubdivisionCrease> creases = default, ReadOnlySpan<double> cornerSharpness = default)
    {
        ArgumentNullException.ThrowIfNull(cage);
        return TryRefine(cage.Controls, ReadFaces(cage), out refinement, creases, cornerSharpness);
    }

    private static ImmutableArray<int>[] ReadFaces(FormControlCage3d cage)
    {
        var faces = new ImmutableArray<int>[cage.Faces.Length];
        for (var i = 0; i < faces.Length; i++)
        {
            var face = cage.Faces[i];
            faces[i] = [face.A, face.B, face.C, face.D];
        }
        return faces;
    }

    private static bool ApplyCreases(SubdivisionTopology topology, ReadOnlySpan<SubdivisionCrease> creases)
    {
        if (creases.IsEmpty)
            return true;
        var assigned = new HashSet<int>();
        foreach (var crease in creases)
        {
            if (!IsSharpness(crease.Sharpness) || !topology.Lookup.TryGetValue(crease.Vertices.Key, out var edge) || !assigned.Add(edge))
                return false;
            topology.Edges[edge] = topology.Edges[edge] with { Sharpness = crease.Sharpness };
        }
        return true;
    }

    /// <summary>Decays semi-sharp subdivision constraints by one step. A sharpness of ten stays permanent.</summary>
    public static double DecaySharpness(double sharpness) => sharpness >= 10 ? 10 : Math.Max(0, sharpness - 1);

    private static bool IsSharpness(double value) => value is >= 0 and <= 10;

    private static bool ValidateControls(ReadOnlySpan<Point3d> controls, ReadOnlySpan<double> corners)
    {
        if (controls.Length is < 1 or > MaximumStepControls)
            return false;
        foreach (var point in controls)
            if (!point.IsFinite)
                return false;
        foreach (var sharpness in corners)
            if (!IsSharpness(sharpness))
                return false;
        return true;
    }

    private static bool TryCalculateStep(ReadOnlySpan<Point3d> controls, ReadOnlySpan<ImmutableArray<int>> faces,
        ReadOnlySpan<SubdivisionEdge> edges, ReadOnlySpan<ImmutableArray<int>> incidence, ReadOnlySpan<double> corners,
        out Point3d[] refined)
    {
        refined = [];
        var result = new Point3d[controls.Length + edges.Length + faces.Length];
        var facePoints = result.AsSpan(controls.Length + edges.Length);
        for (var i = 0; i < faces.Length; i++)
        {
            Vector3d sum = default;
            foreach (var vertex in faces[i])
                sum = sum.Add(controls[vertex].OffsetFrom(default));
            facePoints[i] = sum.Divide(faces[i].Length).AsPoint();
            if (!facePoints[i].IsFinite)
                return false;
        }
        Span<int> incidentFaces = stackalloc int[65];
        Span<SharpNeighbor> sharp = stackalloc SharpNeighbor[65];
        for (var i = 0; i < controls.Length; i++)
        {
            var corner = corners.IsEmpty ? 0 : corners[i];
            result[i] = EvaluateVertex(controls, edges, incidence[i].AsSpan(), facePoints, corner, i, incidentFaces, sharp);
            if (!result[i].IsFinite)
                return false;
        }
        for (var i = 0; i < edges.Length; i++)
        {
            var edge = edges[i];
            var ends = controls[edge.Vertices.Start].OffsetFrom(default).Add(controls[edge.Vertices.End].OffsetFrom(default));
            var smooth = edge.SecondFace is { } second
                ? ends.Add(facePoints[edge.FirstFace].OffsetFrom(default)).Add(facePoints[second].OffsetFrom(default)).Divide(4)
                : ends.Divide(2);
            var sharpness = Math.Min(edge.Sharpness, 1);
            result[controls.Length + i] = smooth.Scale(1 - sharpness).Add(ends.Scale(sharpness / 2)).AsPoint();
            if (!result[controls.Length + i].IsFinite)
                return false;
        }
        refined = result;
        return true;
    }

    private static Point3d EvaluateVertex(ReadOnlySpan<Point3d> controls, ReadOnlySpan<SubdivisionEdge> edges,
        ReadOnlySpan<int> incident, ReadOnlySpan<Point3d> centers, double corner, int vertex, Span<int> faceIds, Span<SharpNeighbor> sharp)
    {
        var p = controls[vertex].OffsetFrom(default);
        Vector3d midpoint = default;
        Vector3d firstBoundary = default;
        Vector3d secondBoundary = default;
        var boundaryCount = 0;
        var faceCount = 0;
        var sharpCount = 0;
        foreach (var id in incident)
        {
            var edge = edges[id];
            var other = edge.Vertices.Start == vertex ? edge.Vertices.End : edge.Vertices.Start;
            var q = controls[other].OffsetFrom(default);
            midpoint = midpoint.Add(p.Add(q).Divide(2));
            AddFace(faceIds, ref faceCount, edge.FirstFace);
            var sharpness = edge.Sharpness;
            if (edge.SecondFace is { } second)
                AddFace(faceIds, ref faceCount, second);
            else
            {
                if (boundaryCount++ == 0)
                    firstBoundary = q;
                else
                    secondBoundary = q;
                sharpness = 10;
            }
            if (sharpness > 0)
            {
                sharp[sharpCount] = new(sharpness, other, sharpCount);
                sharpCount++;
            }
        }
        Vector3d smooth;
        if (boundaryCount == 2)
            smooth = p.Scale(6).Add(firstBoundary).Add(secondBoundary).Divide(8);
        else
        {
            faceIds[..faceCount].Sort();
            Vector3d sum = default;
            foreach (var face in faceIds[..faceCount])
                sum = sum.Add(centers[face].OffsetFrom(default));
            var n = (double)incident.Length;
            smooth = sum.Divide(faceCount).Add(midpoint.Scale(2 / n)).Add(p.Scale(n - 3)).Divide(n);
        }
        sharp[..sharpCount].Sort();
        var surviving = 0;
        var transitions = 0;
        var changeSum = 0d;
        foreach (var crease in sharp[..sharpCount])
            if (crease.Value > 1)
                surviving++;
            else
            {
                transitions++;
                changeSum += crease.Value;
            }
        if (corner is > 0 and <= 1)
        {
            transitions++;
            changeSum += corner;
        }
        var parent = corner > 0 ? 3 : Math.Min(3, sharpCount);
        var child = corner > 1 ? 3 : Math.Min(3, surviving);
        if (parent < 2)
            return smooth.AsPoint();
        var parentPoint = ApplyVertexMask(parent, p, smooth, controls, sharp[..sharpCount]);
        if (parent == child)
            return parentPoint.AsPoint();
        var weight = changeSum / transitions;
        return parentPoint.Scale(weight).Add(ApplyVertexMask(child, p, smooth, controls, sharp[..surviving]).Scale(1 - weight)).AsPoint();
    }

    private static void AddFace(Span<int> faceIds, ref int count, int id)
    {
        if (!faceIds[..count].Contains(id))
            faceIds[count++] = id;
    }

    private static Vector3d ApplyVertexMask(int rule, Vector3d point, Vector3d smooth, ReadOnlySpan<Point3d> controls,
        ReadOnlySpan<SharpNeighbor> sharp) => rule switch
        {
            0 or 1 => smooth,
            2 => point.Scale(6).Add(controls[sharp[0].Vertex].OffsetFrom(default))
                .Add(controls[sharp[1].Vertex].OffsetFrom(default)).Divide(8),
            _ => point,
        };

    private readonly record struct SharpNeighbor(double Value, int Vertex, int Order) : IComparable<SharpNeighbor>
    {
        public int CompareTo(SharpNeighbor other)
        {
            var byValue = other.Value.CompareTo(Value);
            return byValue != 0 ? byValue : Order.CompareTo(other.Order);
        }
    }
}
