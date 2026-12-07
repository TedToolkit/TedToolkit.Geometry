// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's faceted_exchange/triangulate.rs. See NOTICE.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class FacetExchangeOperations
{
    /// <summary>Cuts a planar source polygon and its holes into oriented triangles over their source points.</summary>
    /// <param name="outer">The outer boundary ring, without a required winding.</param>
    /// <param name="holes">The inner boundary rings, or null for a polygon without holes.</param>
    /// <returns>The complete list of retained ring points and their triangles. Holes shorter than three points are skipped.</returns>
    /// <remarks>Collinear points can remain unused. Crossing or touching rings are clipped using the source
    /// fallback and can produce overlapping triangles.</remarks>
    public static FacetPlanarMeshRecord TriangulateFace(ReadOnlySpan<Coordinate2> outer, IReadOnlyList<ImmutableArray<Coordinate2>>? holes = null)
    {
        var outerPoints = Read(outer);
        var holePoints = holes is null ? [] : holes.Select(hole => Read(hole.AsSpan())).ToArray();
        var (points, triangles) = FacetPolygonTriangulation.Triangulate(outerPoints, holePoints);
        return new([.. points.Select(p => new Coordinate2(p.X, p.Y))], WriteTriangles(triangles));

        static Point2d[] Read(ReadOnlySpan<Coordinate2> input)
        {
            var result = new Point2d[input.Length];
            for (var i = 0; i < result.Length; i++)
                result[i] = new(input[i].X, input[i].Y);
            return result;
        }
    }

    /// <summary>Projects a spatial source face onto its fitted orientation and triangulates its rings there.</summary>
    /// <param name="outer">The outer boundary in source coordinates. Its winding controls the normal.</param>
    /// <param name="holes">The inner boundary rings, or null for a face without holes.</param>
    /// <returns>The triangles over the original spatial points. An unresolved outer normal returns all points with no triangles.</returns>
    /// <remarks>Points are preserved in source order and are never moved by the projection.</remarks>
    public static FacetMeshRecord TriangulateFace(ReadOnlySpan<Coordinate3> outer, IReadOnlyList<ImmutableArray<Coordinate3>>? holes = null)
    {
        var outerPoints = FacetFaceConverter.ToKernel(outer);
        var holePoints = holes is null ? [] : holes.Select(hole => FacetFaceConverter.ToKernel(hole.AsSpan())).ToArray();
        var (points, triangles) = FacetPolygonTriangulation.Triangulate(outerPoints, holePoints);
        return new([.. points.Select(Write)], WriteTriangles(triangles));
    }

    /// <summary>Triangulates one polygon from a recovered source facet face set.</summary>
    /// <param name="faceSet">The face set containing the indexed polygon.</param>
    /// <param name="polygonIndex">The zero-based index of the polygon in the face set.</param>
    /// <exception cref="ArgumentNullException"><paramref name="faceSet"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The polygon index is outside the set.</exception>
    /// <exception cref="ArgumentException">A polygon ring refers to a missing point.</exception>
    public static FacetMeshRecord TriangulateFace(FacetFacesRecord faceSet, int polygonIndex)
    {
        ArgumentNullException.ThrowIfNull(faceSet);
        if ((uint)polygonIndex >= faceSet.Polygons.AsSpan().Length)
            throw new ArgumentOutOfRangeException(nameof(polygonIndex));
        var polygon = faceSet.Polygons[polygonIndex];
        var holes = polygon.Holes.IsDefault ? [] : polygon.Holes.Select(ReadRing).ToArray();
        return TriangulateFace(ReadRing(polygon.Outer).AsSpan(), holes);

        ImmutableArray<Coordinate3> ReadRing(ImmutableArray<uint> ring)
        {
            var result = ImmutableArray.CreateBuilder<Coordinate3>(ring.AsSpan().Length);
            foreach (var id in ring.AsSpan())
            {
                if (id >= faceSet.Points.AsSpan().Length)
                    throw new ArgumentException("A polygon ring refers to a missing point.", nameof(faceSet));
                result.Add(faceSet.Points[(int)id]);
            }
            return result.MoveToImmutable();
        }
    }

    private static ImmutableArray<FacetTriangleRecord> WriteTriangles((uint A, uint B, uint C)[] triangles) =>
        [.. triangles.Select(t => new FacetTriangleRecord(t.A, t.B, t.C))];
}
