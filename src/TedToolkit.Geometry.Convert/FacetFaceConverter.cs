using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

internal static class FacetFaceConverter
{
    internal static Point3d[] ToKernel(ReadOnlySpan<Coordinate3> positions)
    {
        var points = new Point3d[positions.Length];
        for (var i = 0; i < points.Length; i++)
        {
            var point = positions[i];
            points[i] = new(point.X, point.Y, point.Z);
        }
        return points;
    }

    internal static (uint A, uint B, uint C)[] ToKernel(ReadOnlySpan<FacetTriangleRecord> triangles)
    {
        var result = new (uint A, uint B, uint C)[triangles.Length];
        for (var i = 0; i < result.Length; i++)
        {
            var triangle = triangles[i];
            result[i] = (triangle.A, triangle.B, triangle.C);
        }
        return result;
    }

    internal static FacetFacesRecord ToRecord(FacetFaces faces) =>
        new([.. faces.Points.Select(p => new Coordinate3(p.X, p.Y, p.Z))],
            [.. faces.Polygons.Select(polygon => new FacetPolygonRecord([.. polygon.Outer],
                [.. polygon.Holes.Select(hole => hole.ToImmutableArray())]))]);
}
