// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the polyhedral integrals and radial edge check in query/poly_properties.rs to indexed triangles.

namespace TedToolkit.Geometry.Tess;

/// <summary>Measures the triangle boundary of an indexed mesh.</summary>
public static class BrepMeshMeasures
{
    private const double MinimumMeasure = 1e-12;

    /// <summary>Checks whether every unoriented triangle edge has exactly two incident triangles.</summary>
    /// <param name="mesh">The mesh whose shared vertex indices define edge incidence.</param>
    /// <returns>True when all edges are paired.</returns>
    /// <remarks>This checks edge incidence. It allows disconnected components and makes no geometric self-intersection test.
    /// An empty mesh vacuously satisfies the edge check.</remarks>
    /// <exception cref="ArgumentNullException">The mesh is null.</exception>
    /// <exception cref="ArgumentException">A mesh array is uninitialized or a triangle repeats or refers to a missing vertex index.</exception>
    public static bool IsManifoldSolid(this BrepMesh mesh)
    {
        RequireMesh(mesh);
        var edges = new Dictionary<(int, int), int>();
        foreach (var triangle in mesh.Triangles)
        {
            RequireTriangle(mesh, triangle);
            Count(triangle.A, triangle.B);
            Count(triangle.B, triangle.C);
            Count(triangle.C, triangle.A);
        }
        return edges.Values.All(count => count == 2);

        void Count(int a, int b)
        {
            var key = (Math.Min(a, b), Math.Max(a, b));
            edges[key] = edges.GetValueOrDefault(key) + 1;
        }
    }

    /// <summary>Calculates the signed volume sum about the midpoint of the mesh bounds.</summary>
    /// <param name="mesh">The indexed triangle boundary.</param>
    /// <returns>The signed sum of tetrahedron volumes, or zero for an empty mesh.</returns>
    /// <remarks>For a closed, consistently wound mesh the magnitude is the enclosed volume. Reversing all triangles
    /// changes the sign. On an open mesh the sum depends on the reference point.</remarks>
    /// <exception cref="ArgumentNullException">The mesh is null.</exception>
    /// <exception cref="ArgumentException">A mesh array is uninitialized, a triangle repeats an index, or a vertex is invalid.</exception>
    /// <exception cref="ArithmeticException">The volume is outside the finite double-precision range.</exception>
    public static double GetSignedVolume(this BrepMesh mesh) => Measure(mesh, area: false);

    /// <summary>Calculates the sum of the triangle areas in square model units.</summary>
    /// <param name="mesh">An open or closed indexed triangle mesh.</param>
    /// <returns>The area, independent of winding, or zero for an empty mesh.</returns>
    /// <exception cref="ArgumentNullException">The mesh is null.</exception>
    /// <exception cref="ArgumentException">A mesh array is uninitialized, a triangle repeats an index, or a vertex is invalid.</exception>
    /// <exception cref="ArithmeticException">The area is outside the finite double-precision range.</exception>
    public static double GetSurfaceArea(this BrepMesh mesh) => Measure(mesh, area: true);

    private static double Measure(BrepMesh mesh, bool area)
    {
        RequireMesh(mesh);
        var (center, scale) = ReadIntegrationFrame(mesh);
        var sum = new CompensatedSum();
        foreach (var triangle in mesh.Triangles)
        {
            var (a, b, c) = ReadTriangle(mesh, triangle, center, scale);
            sum.Add(area ? TriangleArea(a, b, c) : a.Dot(b.Cross(c)) / 6);
        }
        var length = ScaledNumber.From(scale);
        var square = length.Multiply(length);
        var measure = ScaledNumber.From(sum.Value).Multiply(area ? square : square.Multiply(length)).ToDouble();
        if (!double.IsFinite(measure))
            throw new ArithmeticException("The mesh measure exceeds the finite double-precision range.");
        return measure;
    }

    /// <summary>Calculates uniform-density area, mass, centroid, and inertia from a closed triangle mesh.</summary>
    /// <param name="mesh">The indexed triangle boundary. Winding should be consistent within and between components.</param>
    /// <param name="density">The finite mass per cubic model unit, at least 1e-12.</param>
    /// <param name="origin">The finite reference point for inertia and products.</param>
    /// <param name="properties">The mass properties on success, or default.</param>
    /// <returns>True when every edge is paired and the unsigned volume is at least 1e-12.</returns>
    /// <remarks>A global winding reversal gives the same properties. Cavity boundaries should have the opposite winding
    /// from the surrounding shell. The centroid is in world coordinates.</remarks>
    /// <exception cref="ArgumentNullException">The mesh is null.</exception>
    /// <exception cref="ArgumentException">A mesh array is uninitialized, the geometry is invalid, or the origin is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The density is invalid.</exception>
    /// <exception cref="ArithmeticException">A measure is outside the finite double-precision range.</exception>
    public static bool TryGetMassProperties(this BrepMesh mesh, double density, Point3d origin, out BrepMassProperties properties)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        if (!(density >= MinimumMeasure && double.IsFinite(density)))
            throw new ArgumentOutOfRangeException(nameof(density));
        if (!origin.IsFinite)
            throw new ArgumentException("A finite reference origin is required.", nameof(origin));
        properties = default;
        if (!mesh.IsManifoldSolid())
            return false;

        var (center, scale) = ReadIntegrationFrame(mesh);
        var area = new CompensatedSum();
        var volume = new CompensatedSum();
        Span<CompensatedSum> first = stackalloc CompensatedSum[3];
        Span<CompensatedSum> second = stackalloc CompensatedSum[6];
        first.Clear();
        second.Clear();
        Span<Vector3d> axes = stackalloc Vector3d[3];
        Span<double> sums = stackalloc double[3];
        foreach (var triangle in mesh.Triangles)
        {
            var (a, b, c) = ReadTriangle(mesh, triangle, center, scale);
            area.Add(TriangleArea(a, b, c));
            var signed = a.Dot(b.Cross(c)) / 6;
            volume.Add(signed);
            axes[0] = new(a.X, b.X, c.X);
            axes[1] = new(a.Y, b.Y, c.Y);
            axes[2] = new(a.Z, b.Z, c.Z);
            for (var i = 0; i < 3; i++)
            {
                var coordinate = axes[i];
                sums[i] = coordinate.X + coordinate.Y + coordinate.Z;
                first[i].Add(signed * sums[i] / 4);
            }
            for (var i = 0; i < 3; i++)
            for (var j = i; j < 3; j++)
            {
                // Integrate x_i x_j using the second moments of barycentric coordinates.
                var moment = sums[i] * sums[j] + axes[i].Dot(axes[j]);
                second[MomentIndex(i, j)].Add(signed * moment / 20);
            }
        }

        var length = ScaledNumber.From(scale);
        var square = length.Multiply(length);
        var cube = square.Multiply(length);
        var sense = Math.Sign(volume.Value);
        var modelVolume = ScaledNumber.From(Math.Abs(volume.Value)).Multiply(cube).ToDouble();
        if (modelVolume < MinimumMeasure)
            return false;
        var massScale = cube.Multiply(ScaledNumber.From(density));
        var mass = ScaledNumber.From(Math.Abs(volume.Value)).Multiply(massScale);
        var centroid = center.Along(new Vector3d(first[0].Value, first[1].Value, first[2].Value).Divide(volume.Value), scale);
        var areaValue = ScaledNumber.From(area.Value).Multiply(square).ToDouble();

        var firstScale = massScale.Multiply(length);
        var secondScale = massScale.Multiply(square);
        var dx = Difference(center.X, origin.X);
        var dy = Difference(center.Y, origin.Y);
        var dz = Difference(center.Z, origin.Z);
        var fx = ScaledNumber.From(sense * first[0].Value).Multiply(firstScale);
        var fy = ScaledNumber.From(sense * first[1].Value).Multiply(firstScale);
        var fz = ScaledNumber.From(sense * first[2].Value).Multiply(firstScale);
        var xx = Shift(second[0].Value, dx, dx, fx, fx);
        var yy = Shift(second[3].Value, dy, dy, fy, fy);
        var zz = Shift(second[5].Value, dz, dz, fz, fz);
        var inertia = new Vector3d(yy.Add(zz).ToDouble(), zz.Add(xx).ToDouble(), xx.Add(yy).ToDouble());
        var products = new Vector3d(Shift(second[4].Value, dy, dz, fy, fz).ToDouble(),
            Shift(second[2].Value, dz, dx, fz, fx).ToDouble(), Shift(second[1].Value, dx, dy, fx, fy).ToDouble());
        var massValue = mass.ToDouble();
        if (!double.IsFinite(modelVolume) || !double.IsFinite(massValue) || !double.IsFinite(areaValue) ||
            !centroid.IsFinite || !inertia.IsFinite || !products.IsFinite)
            throw new ArithmeticException("The mesh mass properties exceed the finite double-precision range.");

        properties = new(areaValue, modelVolume, massValue, centroid, inertia, products, origin);
        return true;

        ScaledNumber Shift(double centered, ScaledNumber a, ScaledNumber b, ScaledNumber firstA, ScaledNumber firstB) =>
            ScaledNumber.From(sense * centered).Multiply(secondScale)
                .Add(firstA.Multiply(b)).Add(firstB.Multiply(a)).Add(mass.Multiply(a).Multiply(b));

        static ScaledNumber Difference(double position, double reference) =>
            ScaledNumber.From(position).Subtract(ScaledNumber.From(reference));
    }

    private static int MomentIndex(int i, int j) => i switch { 0 => j, 1 => j + 2, _ => 5 };

    private static double TriangleArea(Vector3d a, Vector3d b, Vector3d c) =>
        b.Subtract(a).Cross(c.Subtract(a)).Length / 2;

    private static (Point3d Center, double Scale) ReadIntegrationFrame(BrepMesh mesh)
    {
        if (mesh.Vertices.IsEmpty)
            return (default, 1);
        var minimum = ReadVertex(mesh, 0);
        var maximum = minimum;
        for (var i = 1; i < mesh.Vertices.Length; i++)
        {
            var p = ReadVertex(mesh, i);
            minimum = new(Math.Min(minimum.X, p.X), Math.Min(minimum.Y, p.Y), Math.Min(minimum.Z, p.Z));
            maximum = new(Math.Max(maximum.X, p.X), Math.Max(maximum.Y, p.Y), Math.Max(maximum.Z, p.Z));
        }
        var center = minimum.Midpoint(maximum);
        var scale = Math.Max(minimum.OffsetFrom(center).MaximumMagnitude, maximum.OffsetFrom(center).MaximumMagnitude);
        return (center, scale > 0 ? scale : 1);
    }

    private static (Vector3d A, Vector3d B, Vector3d C) ReadTriangle(BrepMesh mesh, MeshTriangle triangle, Point3d center, double scale)
    {
        RequireTriangle(mesh, triangle);
        return (ReadVertex(mesh, triangle.A).OffsetFrom(center).Divide(scale), ReadVertex(mesh, triangle.B).OffsetFrom(center).Divide(scale),
            ReadVertex(mesh, triangle.C).OffsetFrom(center).Divide(scale));
    }

    private static void RequireTriangle(BrepMesh mesh, MeshTriangle triangle)
    {
        if ((uint)triangle.A >= (uint)mesh.Vertices.Length || (uint)triangle.B >= (uint)mesh.Vertices.Length ||
            (uint)triangle.C >= (uint)mesh.Vertices.Length || triangle.A == triangle.B || triangle.B == triangle.C || triangle.C == triangle.A)
            throw new ArgumentException("A triangle must identify three distinct mesh vertices.", nameof(mesh));
    }

    private static void RequireMesh(BrepMesh mesh)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        if (mesh.Vertices.IsDefault || mesh.Triangles.IsDefault)
            throw new ArgumentException("Mesh vertex and triangle arrays must be initialized.", nameof(mesh));
    }

    private static Point3d ReadVertex(BrepMesh mesh, int index)
    {
        var (x, y, z) = mesh.Vertices[index];
        Point3d point = new(x, y, z);
        if (!point.IsFinite)
            throw new ArgumentException("Mesh vertices must be finite.", nameof(mesh));
        return point;
    }
}
