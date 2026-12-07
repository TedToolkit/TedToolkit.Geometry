using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class MeshCornerNormalsTests
{
    [Test]
    public async Task Should_keep_distinct_face_normals_at_welded_creases()
    {
        var native = await ReadSolidCore();
        var box = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 4, 3, 2));
        var positionsOnly = BrepTessellator.TessellateAll(box, Settings(includeNormals: false));
        var withNormals = BrepTessellator.TessellateAll(box, Settings());
        await Assert.That(positionsOnly.CornerNormals.IsEmpty).IsTrue();
        await Assert.That(positionsOnly.PoleNormalFallbacks.IsEmpty).IsTrue();
        await Assert.That(withNormals.PoleNormalFallbacks.IsEmpty).IsTrue();
        await Assert.That(positionsOnly.Vertices.SequenceEqual(withNormals.Vertices)).IsTrue();
        await Assert.That(positionsOnly.Triangles.SequenceEqual(withNormals.Triangles)).IsTrue();
        await Assert.That(withNormals.CornerNormals.Length).IsEqualTo(withNormals.Triangles.Length);
        var corner = withNormals.Vertices.IndexOf(default);
        await CompareSet(At(withNormals, corner), native["box-corner"]);

        var cylinder = BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 5));
        var mesh = BrepTessellator.TessellateAll(cylinder, Settings());
        await CompareSet(At(mesh, mesh.Vertices.IndexOf(new(3, 0, 0))), native["cylinder-rim"]);
    }

    [Test]
    public async Task Should_evaluate_normals_on_the_quadrilateral_grid_without_interior_refinement()
    {
        var record = BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 5));
        var wall = Array.FindIndex(record.Faces.ToArray(), face => face.SurfaceLabel is CylinderSurfaceRecord);
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.015) { IncludeCornerNormals = true });
        await Assert.That(mesh.CornerNormals.Length).IsEqualTo(mesh.Triangles.Length);
        for (var i = 0; i < mesh.Triangles.Length; i++)
        {
            var t = mesh.Triangles[i];
            if (t.Face != wall)
                continue;
            var normals = mesh.CornerNormals[i];
            await Check(t.A, normals.A);
            await Check(t.B, normals.B);
            await Check(t.C, normals.C);
        }

        async Task Check(int vertex, Vector3d? normal)
        {
            await Assert.That(normal.HasValue).IsTrue();
            var point = mesh.Vertices[vertex];
            await Compare(normal.GetValueOrDefault(), new(point.X / 3, point.Y / 3, 0));
        }
    }

    [Test]
    public async Task Should_keep_unit_normals_at_the_sphere_and_cone_poles()
    {
        var native = await ReadSolidCore();
        foreach (var radius in new[] { 10d, -10d })
        {
            var sphere = BrepTessellator.TessellateAll(BrepConverter.ToRecord(BrepPrimitives.CreateSphere(Frame3d.Identity, radius)), Settings());
            await CompareSet(At(sphere, sphere.Vertices.IndexOf(new(0, 0, -10))), native["sphere-south"]);
            await CompareSet(At(sphere, sphere.Vertices.IndexOf(new(0, 0, 10))), native["sphere-north"]);
        }
        var cone = BrepTessellator.TessellateAll(BrepConverter.ToRecord(BrepPrimitives.CreateCone(Frame3d.Identity, 3, 0, 5)), Settings());
        var apex = At(cone, cone.Vertices.IndexOf(new(0, 0, 5))).ToArray();
        await Assert.That(apex.Length).IsGreaterThan(0);
        foreach (var normal in apex)
        {
            await Assert.That(normal.HasValue).IsTrue();
            var unit = normal.GetValueOrDefault();
            await Assert.That(Length(unit)).IsEqualTo(1).Within(1e-12);
            await Assert.That(unit.Z).IsEqualTo(native["cone-apex"][2]).Within(1e-10);
            await Assert.That(unit.Z).IsEqualTo(3 / Math.Sqrt(34)).Within(1e-10);
        }
    }

    [Test]
    [Arguments(2)]
    [Arguments(3)]
    public async Task Should_use_the_direction_of_each_triangle_at_a_higher_order_pole(int degree)
    {
        var surface = Surface(degree);
        var native = (await ReadSolidCore())[$"pole-limit-{degree}"];
        for (var i = 0; i < 4; i++)
        {
            var u = (2 * i + 1) / 8d;
            await Assert.That(surface.TryEvaluateNormalAlong(u, 0, new(0, 1), out var limit, out var order)).IsTrue();
            await Assert.That(order).IsEqualTo(degree);
            await Assert.That((double)order).IsEqualTo(native[4 * i]);
            await Compare(limit, new(native[4 * i + 1], native[4 * i + 2], native[4 * i + 3]));
        }

        var mesh = Mesh(surface);
        var pole = mesh.TopologicalVertices[0]!.Value;
        var limits = new List<Vector3d>();
        for (var i = 0; i < mesh.Triangles.Length; i++)
        {
            var triangle = mesh.Triangles[i];
            if (triangle.A != pole && triangle.B != pole && triangle.C != pole)
                continue;
            var corners = mesh.CornerNormals[i];
            var (normal, b, c) = triangle.A == pole ? (corners.A, triangle.B, triangle.C) : triangle.B == pole
                ? (corners.B, triangle.C, triangle.A) : (corners.C, triangle.A, triangle.B);
            await Assert.That(normal.HasValue).IsTrue();
            var u = (SurfaceU(mesh.Vertices[b]) + SurfaceU(mesh.Vertices[c])) / 2;
            var length = double.Hypot(2 * u, 1);
            await Compare(normal.GetValueOrDefault(), new(2 * u / length, -1 / length, 0));
            limits.Add(normal.GetValueOrDefault());
        }
        await Assert.That(limits.Count).IsGreaterThan(1);
        await Assert.That(limits.Max(n => n.X) - limits.Min(n => n.X)).IsGreaterThan(.15);

        double SurfaceU(Coordinate3 p) => p.X / Math.Pow(p.Z, degree);
    }

    [Test]
    [Arguments(2, 450)]
    [Arguments(3, -450)]
    public async Task Should_preserve_the_native_pole_order_under_anisotropic_parameter_scaling(int degree, int exponent)
    {
        var widthU = Math.ScaleB(1, exponent);
        var widthV = Math.ScaleB(1, -exponent);
        var surface = Surface(degree).Reparameterize(new Bounds2d(0, 0, widthU, widthV));
        var native = (await ReadSolidCore())[$"pole-limit-{degree}"];
        for (var i = 0; i < 4; i++)
        {
            var point = new Point2d((2 * i + 1) * widthU / 8, 0);
            // An added tangential component does not change this patch's leading coefficient.
            var direction = new Vector2d(widthU / 16, widthV);
            await Assert.That(surface.TryEvaluateNormalAlong(point.X, point.Y, direction, out var normal, out var order)).IsTrue();
            await Assert.That((double)order).IsEqualTo(native[4 * i]);
            await Compare(normal, new(native[4 * i + 1], native[4 * i + 2], native[4 * i + 3]));
        }
    }

    [Test]
    public async Task Should_average_incident_facets_when_the_pole_limit_exceeds_order_three()
    {
        var native = (await ReadSolidCore())["pole-limit-4"];
        await Assert.That(native.Chunk(4).All(sample => sample[0] == -1)).IsTrue();
        var surface = Surface(4);
        await Assert.That(surface.TryEvaluateNormalAlong(.5, 0, new(0, 1), out _, out _)).IsFalse();
        var mesh = Mesh(surface);
        var pole = mesh.TopologicalVertices[0]!.Value;
        var sum = default(Vector3d);
        foreach (var t in mesh.Triangles.Where(t => t.A == pole || t.B == pole || t.C == pole))
        {
            var (a, b, c) = (mesh.Vertices[t.A], mesh.Vertices[t.B], mesh.Vertices[t.C]);
            var x = new Vector3d(b.X - a.X, b.Y - a.Y, b.Z - a.Z);
            var y = new Vector3d(c.X - a.X, c.Y - a.Y, c.Z - a.Z);
            sum = new(sum.X + x.Y * y.Z - x.Z * y.Y, sum.Y + x.Z * y.X - x.X * y.Z, sum.Z + x.X * y.Y - x.Y * y.X);
        }
        var length = Length(sum);
        var expected = new Vector3d(sum.X / length, sum.Y / length, sum.Z / length);
        var actual = At(mesh, pole).ToArray();
        await Assert.That(actual.Length).IsGreaterThan(1);
        foreach (var normal in actual)
        {
            await Assert.That(normal.HasValue).IsTrue();
            await Compare(normal.GetValueOrDefault(), expected);
        }
    }

    /// <summary>Verifies that the indexed mesh reports the same higher-order pole fallback as the native planner.</summary>
    [Test]
    [Arguments(2)]
    [Arguments(4)]
    public async Task Should_report_a_pole_only_when_directional_limits_are_unavailable(int degree)
    {
        var native = (await SolidCoreReference.ReadObservations("tessellation_diagnostics",
            "TEDTOOLKIT_TESSELLATION_DIAGNOSTICS_REFERENCE"))[$"pole-report-{degree}"];
        var mesh = Mesh(Surface(degree));
        await Assert.That(mesh.PoleNormalFallbacks.Length).IsEqualTo((int)native[0]);
        if (native[0] == 0)
            return;

        var report = mesh.PoleNormalFallbacks.Single();
        var vertex = mesh.TopologicalVertices[0]!.Value;
        await Assert.That(report.Face).IsEqualTo((int)native[1]);
        await Assert.That(report.Vertex).IsEqualTo(vertex);
        await Assert.That(mesh.Vertices[vertex]).IsEqualTo(new Coordinate3(native[2], native[3], native[4]));
        await Assert.That(native[5]).IsEqualTo(1d);
        await Assert.That(report.Reason).IsEqualTo(PoleNormalFallbackReason.IndeterminateLimit);
        await Assert.That(report.Resolved).IsTrue();
        await Assert.That(report.Parameters.Length).IsGreaterThan(0);
        await Assert.That(report.Parameters.All(p => p.Y == 0 && p.X >= 0 && p.X <= 1)).IsTrue();
        await Assert.That(report.Parameters.Distinct().Count()).IsEqualTo(report.Parameters.Length);
    }

    private static BrepMesh Mesh(BSplineSurface surface)
    {
        var form = (SplineSurfaceRecord)SurfaceConverter.ToRecord(surface);
        var right = surface.CreateIsoCurveAtU(1);
        var top = surface.CreateIsoCurveAtV(1);
        var left = surface.CreateIsoCurveAtU(0);
        var record = new BrepRecord(BrepRecord.CurrentVersion,
            [new(default, null), new(new(1, 1, 1), null), new(new(0, 0, 1), null)],
            [Edge(right, 0, 1), Edge(top, 2, 1), Edge(left, 0, 2)],
            [new([new(null, 0, false, Line(0, 0, 1, 0)), new(0, null, false, Line(1, 0, 1, 1)),
                new(1, null, true, Line(0, 1, 1, 1)), new(2, null, true, Line(0, 0, 0, 1))])],
            [new(form, [0], false, null)], [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.02, maximumEdgeLength: .32)
        {
            RefineSurfaceInterior = true, IncludeCornerNormals = true,
        });

        static EdgeRecord Edge(BSplineCurve curve, int start, int end) => new(new SplineCurveRecord(curve.Degree,
            [.. curve.ControlPoints.ToArray().Select(p => new Coordinate3(p.X, p.Y, p.Z))], [.. curve.Knots], [.. curve.Weights]),
            0, 1, start, end, false, null);
        static SplineCurve2dRecord Line(double u0, double v0, double u1, double v1) => new(1, [new(u0, v0), new(u1, v1)], [0, 0, 1, 1]);
    }

    private static BSplineSurface Surface(int degree)
    {
        var points = from i in Enumerable.Range(0, 3)
                     from j in Enumerable.Range(0, degree + 1)
                     let power = j == degree ? 1 : 0
                     select new Coordinate3(i * .5 * power, i == 2 ? power : 0, j / (double)degree);
        var knots = Enumerable.Repeat(0d, degree + 1).Concat(Enumerable.Repeat(1d, degree + 1));
        return (BSplineSurface)SurfaceConverter.ToKernel(new SplineSurfaceRecord(2, degree, [.. points], [0, 0, 0, 1, 1, 1], [.. knots], []));
    }

    private static async Task CompareSet(IEnumerable<Vector3d?> candidates, double[] native)
    {
        var observed = candidates.Distinct().ToArray();
        var expected = native.Chunk(3).Select(a => new Vector3d(a[0], a[1], a[2])).ToArray();
        await Assert.That(observed.Length).IsGreaterThan(0);
        foreach (var item in observed)
        {
            await Assert.That(item.HasValue).IsTrue();
            await Assert.That(expected.Any(n => Difference(item.GetValueOrDefault(), n) < 1e-10)).IsTrue();
        }
        foreach (var item in expected)
            await Assert.That(observed.Any(n => n.HasValue && Difference(n.Value, item) < 1e-10)).IsTrue();
    }

    private static IEnumerable<Vector3d?> At(BrepMesh mesh, int vertex)
    {
        for (var i = 0; i < mesh.Triangles.Length; i++)
        {
            var t = mesh.Triangles[i];
            var n = mesh.CornerNormals[i];
            if (t.A == vertex) yield return n.A;
            if (t.B == vertex) yield return n.B;
            if (t.C == vertex) yield return n.C;
        }
    }

    private static async Task Compare(Vector3d actual, Vector3d expected) => await Assert.That(Difference(actual, expected)).IsLessThan(1e-10);
    private static double Difference(Vector3d a, Vector3d b) => Length(new(a.X - b.X, a.Y - b.Y, a.Z - b.Z));
    private static double Length(Vector3d n) => double.Hypot(double.Hypot(n.X, n.Y), n.Z);

    private static BrepTessellationOptions Settings(bool includeNormals = true) => new(.01, maximumEdgeLength: 2)
    {
        MinimumTriangleAngleRadians = 25 * Math.PI / 180, IncludeCornerNormals = includeNormals,
    };

    private static Task<IReadOnlyDictionary<string, double[]>> ReadSolidCore() =>
        SolidCoreReference.ReadObservations("corner_normals", "TEDTOOLKIT_CORNER_NORMALS_SOLIDCORE_REFERENCE");
}
