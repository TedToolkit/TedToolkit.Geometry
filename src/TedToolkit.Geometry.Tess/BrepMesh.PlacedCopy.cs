// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cad-geom/src/placed_copy.rs::mesh_is_placed_copy.

namespace TedToolkit.Geometry.Tess;

public sealed partial record BrepMesh
{
    /// <summary>Tests whether a second mesh is this mesh under the supplied placement.</summary>
    /// <param name="copy">The proposed placed mesh.</param>
    /// <param name="placement">The position and linear direction mapping.</param>
    /// <returns>True when indexed triangles, positions and shading normals agree within their tolerances.</returns>
    /// <remarks>Positions agree per coordinate within 10⁻⁶ times the largest side of the source mesh or one model unit,
    /// whichever is larger. Normals agree per coordinate within 10⁻⁶ after applying only the linear part of the placement.
    /// Source face and edge identifiers do not enter the display-geometry comparison.</remarks>
    public bool IsPlacedCopy(BrepMesh copy, Transform3d placement)
    {
        ArgumentNullException.ThrowIfNull(copy);
        var sourceVertices = Vertices.AsSpan();
        var placedVertices = copy.Vertices.AsSpan();
        var sourceTriangles = Triangles.AsSpan();
        var placedTriangles = copy.Triangles.AsSpan();
        var sourceNormals = CornerNormals.AsSpan();
        var placedNormals = copy.CornerNormals.AsSpan();
        if (sourceVertices.IsEmpty || sourceVertices.Length != placedVertices.Length ||
            sourceTriangles.Length != placedTriangles.Length || sourceNormals.Length != placedNormals.Length)
            return false;

        for (var i = 0; i < sourceTriangles.Length; i++)
        {
            var a = sourceTriangles[i];
            var b = placedTriangles[i];
            if (a.A != b.A || a.B != b.B || a.C != b.C)
                return false;
        }

        var first = sourceVertices[0];
        var origin = new Point3d(first.X, first.Y, first.Z);
        if (!origin.IsFinite)
            return false;
        var bounds = new Bounds3d(origin);
        foreach (var point in sourceVertices[1..])
        {
            var p = new Point3d(point.X, point.Y, point.Z);
            if (!p.IsFinite)
                return false;
            bounds = bounds.Include(p);
        }
        var size = Math.Max(bounds.Max.X - bounds.Min.X,
            Math.Max(bounds.Max.Y - bounds.Min.Y, bounds.Max.Z - bounds.Min.Z));
        if (!double.IsFinite(size))
            return false;
        var tolerance = 1e-6 * Math.Max(1, size);
        for (var i = 0; i < sourceVertices.Length; i++)
        {
            var point = sourceVertices[i];
            var moved = placement.Transform(new Point3d(point.X, point.Y, point.Z));
            var expected = placedVertices[i];
            if (!Within(moved.X, expected.X, tolerance) || !Within(moved.Y, expected.Y, tolerance) ||
                !Within(moved.Z, expected.Z, tolerance))
                return false;
        }

        for (var i = 0; i < sourceNormals.Length; i++)
        {
            var a = sourceNormals[i];
            var b = placedNormals[i];
            if (!NormalMatches(a.A, b.A) || !NormalMatches(a.B, b.B) || !NormalMatches(a.C, b.C))
                return false;
        }
        return true;

        bool NormalMatches(Vector3d? from, Vector3d? to)
        {
            if (from is not { } source)
                return to is null;
            if (to is not { } expected)
                return false;
            var turned = placement.Transform(source);
            return Within(turned.X, expected.X, 1e-6) && Within(turned.Y, expected.Y, 1e-6) &&
                Within(turned.Z, expected.Z, 1e-6);
        }

        static bool Within(double first, double second, double tolerance) => Math.Abs(first - second) <= tolerance;
    }
}
