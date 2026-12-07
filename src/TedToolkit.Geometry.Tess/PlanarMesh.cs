// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Follows the clipped planar fills in solidcore-tess/src/lib.rs and mesher/cdt.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Tess;

/// <summary>Three zero-based vertex indices of an oriented planar triangle.</summary>
public readonly record struct PlanarMeshTriangle(int A, int B, int C);

/// <summary>An indexed mesh in the input plane.</summary>
/// <param name="Vertices">The input boundary vertices in their original order with duplicate closing points removed,
/// followed by any crossings used in the mesh.</param>
/// <param name="Triangles">The oriented triangles. Planar fills use counterclockwise winding.</param>
public sealed record PlanarMesh(ImmutableArray<Point2d> Vertices, ImmutableArray<PlanarMeshTriangle> Triangles);

/// <summary>Produces constrained planar meshes from polygonal regions.</summary>
public static partial class PlanarMeshTessellator
{
    private const int MaximumSites = 500_000;

    /// <summary>Fills the largest-area boundary and subtracts all other loops.</summary>
    /// <param name="boundaries">Implicitly or explicitly closed boundaries in either winding.
    /// If areas tie, the last largest loop is the outline.</param>
    /// <returns>A mesh in the input plane. A region without area has no triangles.</returns>
    /// <exception cref="ArgumentException">A boundary is missing, has fewer than three finite points
    /// after removing its closing duplicate, exceeds the vertex limit, or cannot be resolved as a constraint.</exception>
    public static PlanarMesh Triangulate(IReadOnlyList<IReadOnlyList<Point2d>> boundaries)
    {
        ArgumentNullException.ThrowIfNull(boundaries);
        return Fill([boundaries], nameof(boundaries));
    }

    /// <summary>Fills the union of polygonal regions as one indexed mesh.</summary>
    /// <param name="regions">The regions to fill. The largest loop by absolute area defines each outline.
    /// Other loops subtract material from that region. The last largest loop wins an area tie.</param>
    /// <returns>A mesh in the input plane. Intersecting or abutting regions share vertices and edges.</returns>
    /// <exception cref="ArgumentException">A region or boundary is missing or invalid, the vertex limit is exceeded,
    /// or the boundaries cannot be resolved as constraints.</exception>
    public static PlanarMesh TriangulateUnion(IReadOnlyList<IReadOnlyList<IReadOnlyList<Point2d>>> regions)
    {
        ArgumentNullException.ThrowIfNull(regions);
        return Fill(regions, nameof(regions));
    }

    private static PlanarMesh Fill(IReadOnlyList<IReadOnlyList<IReadOnlyList<Point2d>>> regions, string argument)
    {
        if (regions.Count == 0)
            throw new ArgumentException("At least one planar region is required.", argument);

        var vertices = ImmutableArray.CreateBuilder<Point2d>();
        var siteToVertex = new List<int>();
        var sites = new PlanarMeshConstraints(MaximumSites, argument);
        var material = new List<Region>(regions.Count);
        foreach (var region in regions)
        {
            if (region is not { Count: > 0 })
                throw new ArgumentException("A planar region needs an outline.", argument);
            var loops = new List<IReadOnlyList<int>>(region.Count);
            var outer = 0;
            var largest = double.NegativeInfinity;
            foreach (var boundary in region)
            {
                var count = boundary?.Count ?? 0;
                if (count > 1 && boundary![0] == boundary[count - 1])
                    count--;
                if (count < 3 || count > MaximumSites - vertices.Count)
                    throw new ArgumentException($"Planar boundaries need three finite points each and at most {MaximumSites} points in total.", argument);
                var loop = new int[count];
                for (var i = 0; i < count; i++)
                {
                    var point = boundary![i];
                    if (!double.IsFinite(point.X) || !double.IsFinite(point.Y))
                        throw new ArgumentException("Planar boundary coordinates must be finite.", argument);
                    var site = sites.AddSite(point);
                    if (site == siteToVertex.Count)
                        siteToVertex.Add(vertices.Count);
                    loop[i] = site;
                    vertices.Add(point);
                }
                sites.AddBoundary(loop);
                var area = AbsoluteArea(sites.Points, loop);
                if (area >= largest)
                {
                    largest = area;
                    outer = loops.Count;
                }
                loops.Add(loop);
            }
            material.Add(new(sites.Points, loops, outer));
        }

        var constraints = sites.SplitBoundaries();
        var triangles = PlanarTriangulation.TriangulateClipped(sites.Points, constraints,
            point => material.Any(region => region.Contains(point)))
            ?? throw new ArgumentException("The planar boundaries could not be triangulated.", argument);
        var indices = Enumerable.Repeat(-1, sites.Points.Count).ToArray();
        siteToVertex.CopyTo(indices);
        var result = triangles.Select(t => new PlanarMeshTriangle(Index(t.A), Index(t.B), Index(t.C))).ToImmutableArray();
        return new(vertices.ToImmutable(), result);

        int Index(int site)
        {
            if (indices[site] < 0)
            {
                indices[site] = vertices.Count;
                vertices.Add(sites.Points[site]);
            }
            return indices[site];
        }
    }

    private static double AbsoluteArea(List<Point2d> points, int[] loop)
    {
        var area = 0d;
        var origin = points[loop[0]];
        for (var i = 1; i < loop.Length - 1; i++)
            area += PlanarSegment.Cross(points[loop[i]].OffsetFrom(origin), points[loop[i + 1]].OffsetFrom(origin));
        return Math.Abs(area);
    }

    private sealed class Region(List<Point2d> points, List<IReadOnlyList<int>> loops, int outer)
    {
        private readonly Point2d _min = new(loops[outer].Min(i => points[i].X), loops[outer].Min(i => points[i].Y));
        private readonly Point2d _max = new(loops[outer].Max(i => points[i].X), loops[outer].Max(i => points[i].Y));

        internal bool Contains(Point2d point)
        {
            if (point.X < _min.X || point.X > _max.X || point.Y < _min.Y || point.Y > _max.Y ||
                !Contains(loops[outer], point))
                return false;
            for (var i = 0; i < loops.Count; i++)
                if (i != outer && Contains(loops[i], point))
                    return false;
            return true;
        }

        private bool Contains(IReadOnlyList<int> loop, Point2d point)
        {
            var inside = false;
            var a = points[loop[^1]];
            foreach (var index in loop)
            {
                var b = points[index];
                if ((a.Y > point.Y) != (b.Y > point.Y) &&
                    point.X - a.X < (point.Y - a.Y) / (b.Y - a.Y) * (b.X - a.X))
                    inside = !inside;
                a = b;
            }
            return inside;
        }
    }
}
