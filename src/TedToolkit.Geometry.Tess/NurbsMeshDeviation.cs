// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts nurbs-grid-mesh/src/deviation.rs.

namespace TedToolkit.Geometry.Tess;

/// <summary>Distances measured from sample points of a mesh to a NURBS surface.</summary>
/// <param name="Maximum">The largest sampled distance.</param>
/// <param name="MeanTriangleMaximum">The mean over triangle maxima.</param>
/// <param name="TrianglesOverTolerance">The number of triangles with a sample above the tolerance.</param>
/// <param name="TriangleCount">The number of triangles measured.</param>
/// <param name="WorstTriangle">The first triangle with the largest deviation, or null for an empty mesh.</param>
public readonly record struct NurbsMeshDeviation(double Maximum, double MeanTriangleMaximum, int TrianglesOverTolerance,
    int TriangleCount, int? WorstTriangle)
{
    private static readonly (double A, double B, double C)[] SampleWeights =
    [
        (1d / 3, 1d / 3, 1d / 3), (.5, .5, 0), (0, .5, .5), (.5, 0, .5),
        (2d / 3, 1d / 6, 1d / 6), (1d / 6, 2d / 3, 1d / 6), (1d / 6, 1d / 6, 2d / 3),
    ];

    /// <summary>Measures each triangle at its centroid, side midpoints and three interior points.</summary>
    /// <param name="surface">The exact surface.</param>
    /// <param name="mesh">Indexed spatial vertices and their corresponding surface parameters.</param>
    /// <param name="tolerance">The finite nonnegative distance criterion in model units.</param>
    /// <returns>Distances to locally projected surface points, seeded from each sample's interpolated parameters.</returns>
    /// <remarks>A sample on a boundary chord includes error introduced by the authored trim polyline.</remarks>
    /// <exception cref="ArgumentNullException">The mesh or surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or nonfinite.</exception>
    /// <exception cref="ArgumentException">A triangle references a missing or nonfinite vertex.</exception>
    public static NurbsMeshDeviation Measure(BSplineSurface surface, TrimmedNurbsMesh mesh, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(surface);
        ArgumentNullException.ThrowIfNull(mesh);
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (mesh.Triangles.IsDefaultOrEmpty)
            return default;

        var maximum = 0d;
        var mean = 0d;
        var count = 0;
        var worst = 0;
        for (var i = 0; i < mesh.Triangles.Length; i++)
        {
            var triangle = mesh.Triangles[i];
            var a = Vertex(triangle.A);
            var b = Vertex(triangle.B);
            var c = Vertex(triangle.C);
            var distance = 0d;
            foreach (var (wa, wb, wc) in SampleWeights)
            {
                var position = Interpolate(Interpolate(a.Position, b.Position, wb / (wa + wb)), c.Position, wc);
                var seed = new Point2d(wa * a.Parameters.X + wb * b.Parameters.X + wc * c.Parameters.X,
                    wa * a.Parameters.Y + wb * b.Parameters.Y + wc * c.Parameters.Y);
                distance = Math.Max(distance, surface.FindFootNear(position, seed).Distance);
            }
            if (distance > maximum)
            {
                maximum = distance;
                worst = i;
            }
            mean += (distance - mean) / (i + 1);
            if (distance > tolerance)
                count++;
        }
        return new(maximum, mean, count, mesh.Triangles.Length, worst);

        NurbsTrimVertex Vertex(int index)
        {
            if (mesh.Vertices.IsDefaultOrEmpty || (uint)index >= (uint)mesh.Vertices.Length)
                throw new ArgumentException("A mesh triangle references a missing vertex.", nameof(mesh));
            var vertex = mesh.Vertices[index];
            if (!vertex.IsFinite)
                throw new ArgumentException("A mesh triangle references a nonfinite vertex.", nameof(mesh));
            return vertex;
        }
    }

    private static Point3d Interpolate(Point3d a, Point3d b, double fraction) =>
        new(double.Lerp(a.X, b.X, fraction), double.Lerp(a.Y, b.Y, fraction), double.Lerp(a.Z, b.Z, fraction));
}
