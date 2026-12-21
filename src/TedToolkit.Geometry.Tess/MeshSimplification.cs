// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the quadric edge collapse in SolidCore's solidcore-tess/src/simplify.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Tess;

/// <summary>Determines the order used to assign a welded index to each distinct vertex.</summary>
public enum MeshVertexWeldOrder
{
    /// <summary>Visit the source vertices in index order.</summary>
    VertexOrder,
    /// <summary>Visit the corners of each source triangle in order, as for a triangle soup.</summary>
    TriangleOrder,
}

/// <summary>An indexed approximation of a triangle mesh at one reduction level.</summary>
/// <param name="Vertices">The retained vertex positions.</param>
/// <param name="Triangles">Triangles indexed into <paramref name="Vertices"/> with their surviving source face IDs.</param>
/// <param name="SampledDeviation">The running maximum of the distances from the vertices and triangle centroids
/// of either mesh to the other mesh, including previous levels, in model units.</param>
public sealed record TriangleMeshLevel(ImmutableArray<Point3d> Vertices, ImmutableArray<MeshTriangle> Triangles,
    double SampledDeviation);

/// <summary>Reduces indexed triangle meshes using quadric error metrics.</summary>
public static partial class MeshSimplification
{
    /// <summary>Simplifies an indexed mesh in one pass, capturing a mesh at each effective target.</summary>
    /// <param name="vertices">The mesh vertices in source index order.</param>
    /// <param name="triangles">The source triangles.</param>
    /// <param name="targetTriangleCounts">Nonnegative counts considered in the supplied order, normally largest first.</param>
    /// <param name="weldOrder">The visitation order for assigning welded indices and breaking cost ties.</param>
    /// <param name="cancellationToken">Cancels preprocessing, edge collapse, and deviation measurement.</param>
    /// <returns>The successively coarser meshes and bidirectional sampled deviations.</returns>
    /// <remarks>Exactly coincident vertices are welded. Triangles with invalid indices, nonfinite vertices,
    /// or repeated welded corners are skipped. Collapse weights open boundaries and refuses changes that fold faces
    /// or join sheets. Targets at or above the current count are skipped. Each emitted level is at least 20 percent
    /// smaller than the previous level or source. A level with no remaining triangles or a nonfinite reverse deviation
/// is omitted along with any coarser levels. An input with more than 50 million triangles yields no levels.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A count is negative or the weld order is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static ImmutableArray<TriangleMeshLevel> CreateLevels(ReadOnlySpan<Point3d> vertices, ReadOnlySpan<MeshTriangle> triangles,
        ReadOnlySpan<int> targetTriangleCounts, MeshVertexWeldOrder weldOrder = MeshVertexWeldOrder.VertexOrder,
        CancellationToken cancellationToken = default)
    {
        if (weldOrder is not (MeshVertexWeldOrder.VertexOrder or MeshVertexWeldOrder.TriangleOrder))
            throw new ArgumentOutOfRangeException(nameof(weldOrder));
        foreach (var target in targetTriangleCounts)
            ArgumentOutOfRangeException.ThrowIfNegative(target, nameof(targetTriangleCounts));
        cancellationToken.ThrowIfCancellationRequested();
        if (triangles.IsEmpty || triangles.Length > 50_000_000 || targetTriangleCounts.IsEmpty)
            return [];

        var (positions, facets) = Weld(vertices, triangles, weldOrder, cancellationToken);
        if (facets.Length == 0)
            return [];
        var original = new MeshSurface(positions, facets, cancellationToken);
        var collapse = new MeshCollapser(positions, facets, cancellationToken);
        var levels = ImmutableArray.CreateBuilder<TriangleMeshLevel>();
        var previous = collapse.TriangleCount;
        var deviation = 0d;
        foreach (var target in targetTriangleCounts)
        {
            if (target >= previous)
                continue;
            collapse.CollapseTo(target);
            if ((long)collapse.TriangleCount * 5 > (long)previous * 4)
                break;
            previous = collapse.TriangleCount;
            var (points, faces, seeds, fans) = collapse.Snapshot();
            if (faces.IsEmpty)
                break;
            var strays = original.MeasureDeviation(points, faces, seeds, deviation);
            var retained = new MeshSurface(points.AsSpan(), faces.AsSpan(), cancellationToken);
            // Measure the part of the original surface omitted by this level as well as where the level strays.
            deviation = original.MeasureReverseDeviation(retained, positions, facets, fans, strays);
            if (!double.IsFinite(deviation))
                break;
            levels.Add(new(points, faces, deviation));
        }
        return levels.ToImmutable();
    }

    private static (Point3d[] Positions, MeshTriangle[] Triangles) Weld(ReadOnlySpan<Point3d> vertices,
        ReadOnlySpan<MeshTriangle> triangles, MeshVertexWeldOrder order, CancellationToken cancellationToken)
    {
        var map = new int[vertices.Length];
        Array.Fill(map, -1);
        var positions = new List<Point3d>();
        var byPosition = new Dictionary<Point3d, int>();
        if (order == MeshVertexWeldOrder.VertexOrder)
            for (var i = 0; i < vertices.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                WeldVertex(i, vertices[i]);
            }

        var facets = new List<MeshTriangle>(triangles.Length);
        foreach (var f in triangles)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if ((uint)f.A >= vertices.Length || (uint)f.B >= vertices.Length || (uint)f.C >= vertices.Length)
                continue;
            if (order == MeshVertexWeldOrder.TriangleOrder)
            {
                WeldVertex(f.A, vertices[f.A]);
                WeldVertex(f.B, vertices[f.B]);
                WeldVertex(f.C, vertices[f.C]);
            }
            var (a, b, c) = (map[f.A], map[f.B], map[f.C]);
            if (a >= 0 && b >= 0 && c >= 0 && a != b && b != c && c != a)
                facets.Add(new(a, b, c, f.Face));
        }

        var used = new bool[positions.Count];
        foreach (var t in facets)
            used[t.A] = used[t.B] = used[t.C] = true;
        var compact = new int[positions.Count];
        var kept = 0;
        for (var i = 0; i < used.Length; i++)
            if (used[i])
            {
                compact[i] = kept;
                positions[kept++] = positions[i];
            }
        if (kept == positions.Count)
            return (positions.ToArray(), facets.ToArray());
        positions.RemoveRange(kept, positions.Count - kept);
        for (var i = 0; i < facets.Count; i++)
        {
            var t = facets[i];
            facets[i] = new(compact[t.A], compact[t.B], compact[t.C], t.Face);
        }
        return (positions.ToArray(), facets.ToArray());

        void WeldVertex(int index, Point3d p)
        {
            if (map[index] >= 0 || !p.IsFinite)
                return;
            if (!byPosition.TryGetValue(p, out var vertex))
            {
                byPosition.Add(p, vertex = positions.Count);
                positions.Add(p);
            }
            map[index] = vertex;
        }
    }

    private static bool HasCorner(MeshTriangle t, int vertex) => t.A == vertex || t.B == vertex || t.C == vertex;

    private static Vector3d Normal(Point3d a, Point3d b, Point3d c) => b.OffsetFrom(a).Cross(c.OffsetFrom(a));

    private static bool TryUnit(Vector3d vector, out Vector3d unit)
    {
        var length = Math.Sqrt(vector.LengthSquared);
        if (!(length > 0 && double.IsFinite(length)))
        {
            unit = default;
            return false;
        }
        unit = vector.Divide(length);
        return true;
    }
}
