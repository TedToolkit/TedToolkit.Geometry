namespace TedToolkit.Geometry.Tess;

/// <summary>Builds spatial queries over indexed boundary mesh triangles.</summary>
public static class BrepMeshRayQueries
{
    /// <summary>Creates a reusable voxel index over the triangles of a B-rep mesh.</summary>
    /// <param name="mesh">The boundary mesh to index.</param>
    /// <param name="bounds">Finite positive-volume grid bounds enclosing the mesh expanded by twice the tolerance.</param>
    /// <param name="dimensions">The positive cell count along each axis.</param>
    /// <param name="tolerance">The finite nonnegative boundary tolerance in model units.</param>
    /// <returns>An index returning the original triangle and source face indices.</returns>
    /// <remarks>Zero-area triangles are skipped. The indexed normal follows the triangle winding.</remarks>
    /// <exception cref="ArgumentNullException">The mesh is null.</exception>
    /// <exception cref="ArgumentException">The grid does not enclose the padded triangles or a triangle references
    /// a missing or nonfinite vertex.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The dimensions or tolerance are invalid.</exception>
    public static PolygonRayIndex<(int Triangle, int Face)> CreateRayIndex(this BrepMesh mesh, Bounds3d bounds,
        VoxelIndex dimensions, double tolerance = 1e-5)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var faces = new List<PolygonRayFace<(int Triangle, int Face)>>(mesh.Triangles.Length);
        Span<Point3d> vertices = stackalloc Point3d[3];
        for (var index = 0; index < mesh.Triangles.Length; index++)
        {
            var triangle = mesh.Triangles[index];
            vertices[0] = ReadVertex(triangle.A);
            vertices[1] = ReadVertex(triangle.B);
            vertices[2] = ReadVertex(triangle.C);
            if (PolygonFace3d.TryGetAreaDirection(vertices, out _))
                faces.Add(new((index, triangle.Face), new(vertices, tolerance: tolerance)));
        }
        return new(bounds, dimensions, System.Runtime.InteropServices.CollectionsMarshal.AsSpan(faces));

        Point3d ReadVertex(int index)
        {
            if ((uint)index >= (uint)mesh.Vertices.Length)
                throw new ArgumentException("A triangle references a missing vertex.", nameof(mesh));
            var vertex = mesh.Vertices[index];
            var point = new Point3d(vertex.X, vertex.Y, vertex.Z);
            if (!point.IsFinite)
                throw new ArgumentException("A triangle references a nonfinite vertex.", nameof(mesh));
            return point;
        }
    }
}
