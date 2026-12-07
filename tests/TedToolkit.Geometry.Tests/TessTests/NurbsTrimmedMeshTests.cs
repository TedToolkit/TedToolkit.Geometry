using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class NurbsTrimmedMeshTests
{
    [Test]
    [Arguments("disk", 900d, 200)]
    [Arguments("hole", -200d, 100)]
    [Arguments("reverse", -200d, 100)]
    [Arguments("tiny", -.0006, 12)]
    [Arguments("reflex", 0d, 1)]
    public async Task Should_preserve_planar_material_with_clipped_cells(string name, double polygonFactor, int count)
    {
        var plane = Plane();
        var square = Polygon(plane, new(.1, .1), new(.9, .1), new(.9, .9), new(.1, .9));
        NurbsTrimVertex[][] loops = name switch
        {
            "disk" => [Circle(plane, new(.5, .5), .3, count)],
            "tiny" => [Circle(plane, new(.53, .47), .001, count), square],
            "reflex" => [Polygon(plane, new(0, 1), new(0, 0), new(.1, 0), new(1, 0), new(1, .09), new(.1, .09), new(.1, 1))],
            _ => [square, Circle(plane, new(.5, .5), .2, count)],
        };
        var reverse = name == "reverse";
        var mesh = NurbsSurfaceTessellator.Tessellate(plane, loops, .01, reverse);
        var want = (await ReadSolidCore())[$"nurbs-trim-{name}"];
        var measured = Measure(plane, mesh);
        var offset = name switch { "disk" => 0, "reflex" => 18.1, _ => 64 };
        var area = offset + polygonFactor * Math.Sin(Math.Tau / count);
        await Assert.That(measured.Area).IsEqualTo(area).Within(1e-9);
        await Assert.That(measured.Area).IsEqualTo(want[5]).Within(1e-9);
        await Assert.That(measured.ProjectedArea).IsEqualTo(want[6]).Within(1e-9);
        await Assert.That(measured.Against).IsEqualTo(reverse ? mesh.Triangles.Length : 0)
            .Because($"smallest facet {measured.MinimumArea:R}, dropped {mesh.DroppedDegenerateTriangles}");
        await Assert.That(mesh.GridSize).IsEqualTo(((int)want[0], (int)want[1]));
        await Assert.That(measured.Edges.Values.Max()).IsEqualTo(2);
        await AssertBoundaryChords(mesh, loops, measured.Edges);
    }

    [Test]
    [Arguments("cylinder", .005)]
    [Arguments("torus", .05)]
    [Arguments("pole", .04)]
    public async Task Should_tessellate_curved_trims_close_to_the_support_and_facing_out(string name, double tolerance)
    {
        var surface = name switch
        {
            "cylinder" => NurbsMeshGridTests.QuarterCylinder(),
            "torus" => QuarterTorus(),
            _ => Dome(),
        };
        NurbsTrimVertex[][] loops = name switch
        {
            "cylinder" => [[.. Enumerable.Range(0, 65).Select(i => On(surface, new(i / 64d, 0))),
                .. Enumerable.Range(0, 65).Reverse().Select(i => On(surface, new(i / 64d, 1)))]],
            "torus" => [Domain(surface, 32), Circle(surface, new(.47, .41), .35, 24, reverse: true)],
            _ => [Domain(surface, 60)],
        };
        var mesh = NurbsSurfaceTessellator.Tessellate(surface, loops, tolerance);
        var want = (await ReadSolidCore())[$"nurbs-trim-{name}"];
        var measured = Measure(surface, mesh);
        var deviation = NurbsMeshDeviation.Measure(surface, mesh, tolerance);
        await Assert.That(measured.Against).IsEqualTo((int)want[7]);
        await Assert.That(measured.Edges.Values.Count(incidence => incidence > 2)).IsEqualTo((int)want[8]);
        await Assert.That(mesh.GridSize).IsEqualTo(((int)want[0], (int)want[1]));
        await Assert.That(mesh.RefinedLines).IsEqualTo((int)want[12]);
        await Assert.That(deviation.TrianglesOverTolerance).IsEqualTo((int)want[11]);
        var statistics = $"area {measured.Area:R} vs {want[5]:R}, max {deviation.Maximum:R} vs {want[9]:R}, mean {deviation.MeanTriangleMaximum:R} vs {want[10]:R}; {mesh.Triangles.Length} vs {want[3]} triangles";
        await Assert.That(measured.Area).IsEqualTo(want[5]).Within(1e-8).Because(statistics);
        await Assert.That(deviation.Maximum).IsEqualTo(want[9]).Within(1e-8);
        await Assert.That(deviation.MeanTriangleMaximum).IsEqualTo(want[10]).Within(1e-8);
        await Assert.That(deviation.Maximum).IsLessThanOrEqualTo(tolerance);
        if (name == "pole")
        {
            await Assert.That(mesh.DroppedDegenerateTriangles).IsGreaterThan(0);
            await Assert.That(measured.MinimumArea).IsGreaterThan(0);
        }
        else
            await AssertBoundaryChords(mesh, loops, measured.Edges);
    }

    [Test]
    public async Task Should_clip_a_high_degree_surface_and_measure_its_shared_grid()
    {
        const int degree = 7;
        const int nu = 29;
        const int nv = 25;
        const int samples = 64;
        const double holeRadius = .19;
        const double tolerance = .005;
        var ku = Knots(nu);
        var kv = Knots(nv);
        var controls = new Point3d[nu * nv];
        for (var i = 0; i < nu; i++)
        {
            var u = Greville(ku, i);
            for (var j = 0; j < nv; j++)
            {
                var v = Greville(kv, j);
                controls[i * nv + j] = new(10 * u, 10 * v, 12 * u * (1 - u) * (v - .5));
            }
        }
        var surface = new BSplineSurface(degree, degree, controls, ku, kv);
        NurbsTrimVertex[][] loops = [Domain(surface, samples), Circle(surface, new(.47, .41), holeRadius, samples, reverse: true)];
        var mesh = NurbsSurfaceTessellator.Tessellate(surface, loops, tolerance);
        var measured = Measure(surface, mesh);
        var deviation = NurbsMeshDeviation.Measure(surface, mesh, tolerance);
        var want = (await SolidCoreReference.ReadObservations("dense_nurbs_mesh", "TEDTOOLKIT_DENSE_NURBS_MESH_REFERENCE"))["nurbs-trim-dense"];

        await Assert.That(mesh.GridSize).IsEqualTo(((int)want[0], (int)want[1]));
        await Assert.That(mesh.RefinedLines).IsEqualTo((int)want[12]);
        await Assert.That(measured.Against).IsEqualTo(0);
        await Assert.That(measured.Edges.Values.Max()).IsEqualTo(2);
        await Assert.That(measured.Area).IsEqualTo(want[5]).Within(1e-8);
        var projected = 100 * (1 - samples * holeRadius * holeRadius * Math.Sin(Math.Tau / samples) / 2);
        await Assert.That(measured.ProjectedArea).IsEqualTo(projected).Within(1e-8);
        await Assert.That(measured.ProjectedArea).IsEqualTo(want[6]).Within(1e-8);
        await Assert.That(deviation.Maximum).IsEqualTo(want[9]).Within(1e-8);
        await Assert.That(deviation.MeanTriangleMaximum).IsEqualTo(want[10]).Within(1e-8);
        await Assert.That(deviation.TrianglesOverTolerance).IsEqualTo((int)want[11]);
        await AssertBoundaryChords(mesh, loops, measured.Edges);

        static double[] Knots(int count) => [.. new double[degree],
            .. Enumerable.Range(0, count - degree + 1).Select(i => i / (double)(count - degree)),
            .. Enumerable.Repeat(1d, degree)];

        static double Greville(double[] knots, int index)
        {
            var sum = 0d;
            for (var i = 1; i <= degree; i++)
                sum += knots[index + i];
            return sum / degree;
        }
    }

    [Test]
    public async Task Should_meet_along_the_same_authored_edge_when_grids_differ()
    {
        var surface = Plane();
        var lower = Polygon(surface, new(0, 0), new(1, 0), new(1, .5), new(0, .5));
        var upper = Polygon(surface, new(0, .5), new(1, .5), new(1, 1), new(0, 1));
        var left = NurbsSurfaceTessellator.Tessellate(surface, [lower], .01, minimumCells: 5);
        var right = NurbsSurfaceTessellator.Tessellate(surface, [upper], .01, minimumCells: 9);
        await Assert.That(left.GridSize.U).IsNotEqualTo(right.GridSize.U);
        foreach (var mesh in new[] { left, right })
        {
            var measured = Measure(surface, mesh);
            var lengths = measured.Edges.Where(pair => pair.Value == 1)
                .Select(pair => (mesh.Vertices[pair.Key.A].Position, mesh.Vertices[pair.Key.B].Position))
                .Where(pair => pair.Item1.Y == 5 && pair.Item2.Y == 5)
                .Sum(pair => pair.Item1.OffsetFrom(pair.Item2).Length);
            await Assert.That(lengths).IsEqualTo(10).Within(1e-12);
        }
    }

    [Test]
    public async Task Should_reject_nonfinite_and_out_of_domain_trim_data()
    {
        var plane = Plane();
        var bad = Polygon(plane, new(.2, .2), new(.8, .2), new(.2, .8));
        bad[0] = bad[0] with { Position = new(double.PositiveInfinity, 0, 0) };
        await Assert.That(() => NurbsSurfaceTessellator.Tessellate(plane, [bad], .01)).Throws<ArgumentException>();
        bad[0] = new(new(1.01, .2), new(10, 2, 0));
        await Assert.That(() => NurbsSurfaceTessellator.Tessellate(plane, [bad], .01)).Throws<ArgumentException>();
        await Assert.That(() => NurbsSurfaceTessellator.Tessellate(plane, [], .01)).Throws<ArgumentException>();
    }

    [Test]
    [Arguments("valid", 0, null)]
    [Arguments("empty", 2, NurbsMeshingFailureKind.NoBoundaryLoops)]
    [Arguments("short", 2, NurbsMeshingFailureKind.NoBoundaryLoops)]
    [Arguments("nonfinite", 1, NurbsMeshingFailureKind.InvalidBoundary)]
    [Arguments("tolerance", 1, NurbsMeshingFailureKind.InvalidOptions)]
    [Arguments("collapsed-hole", 3, NurbsMeshingFailureKind.LoopInsideCell)]
    [Arguments("overlap", 4, NurbsMeshingFailureKind.OpenCell)]
    public async Task Should_match_native_grid_refusals_and_report_the_open_cell(
        string name, int nativeResult, NurbsMeshingFailureKind? reason)
    {
        var plane = Plane();
        var square = Polygon(plane, new(0, 0), new(1, 0), new(1, 1), new(0, 1));
        var inner = Polygon(plane, new(.125, .125), new(.75, .125), new(.75, .75), new(.125, .75));
        NurbsTrimVertex[][] loops = name switch
        {
            "empty" => [],
            "short" => [Polygon(plane, new(0, 0), new(1, 1))],
            "nonfinite" => [[square[0], square[1], new(new(double.NaN, 1), new(0, 10, 0))]],
            "collapsed-hole" => [square, Polygon(plane, new(.3, .4), new(.3, .4), new(.3, .4), new(.3, .4))],
            "overlap" => [square, inner, inner],
            _ => [square],
        };
        var tolerance = name == "tolerance" ? double.PositiveInfinity : .01;
        var observations = await SolidCoreReference.ReadObservations("nurbs_mesh_refusals", "TEDTOOLKIT_NURBS_MESH_REFUSALS_REFERENCE");
        var row = observations[name];

        await Assert.That(row[0]).IsEqualTo(nativeResult);
        if (NurbsSurfaceTessellator.TryTessellate(plane, loops, tolerance, out var mesh, out var failure))
        {
            await Assert.That(nativeResult).IsEqualTo(0);
            await Assert.That(failure).IsNull();
            await Assert.That(mesh.GridSize).IsEqualTo(((int)row[1], (int)row[2]));
            await Assert.That(mesh.Triangles.Length).IsEqualTo((int)row[3]);
            var expected = NurbsSurfaceTessellator.Tessellate(plane, loops, tolerance);
            await Assert.That(mesh.Triangles.SequenceEqual(expected.Triangles)).IsTrue();
            await Assert.That(mesh.Vertices.SequenceEqual(expected.Vertices)).IsTrue();
        }
        else
        {
            await Assert.That(nativeResult).IsNotEqualTo(0);
            await Assert.That(mesh).IsNull();
            await Assert.That<NurbsMeshingFailureKind?>(failure.Kind).IsEqualTo(reason);
            await Assert.That(failure.Cell).IsEqualTo(nativeResult == 4 ? ((int)row[1], (int)row[2]) : null);
            if (name == "tolerance")
                await Assert.That(() => NurbsSurfaceTessellator.Tessellate(plane, loops, tolerance)).Throws<ArgumentOutOfRangeException>();
            else
                await Assert.That(() => NurbsSurfaceTessellator.Tessellate(plane, loops, tolerance)).Throws<ArgumentException>();
        }
    }

    [Test]
    public async Task Should_refuse_an_oversize_grid_before_allocating_its_vertices()
    {
        var plane = Plane();
        var square = Polygon(plane, new(0, 0), new(1, 0), new(1, 1), new(0, 1));
        const int minimumCells = 7000;

        var success = NurbsSurfaceTessellator.TryTessellate(plane, [square], .01, out var mesh, out var failure,
            minimumCells: minimumCells, maximumDivisionsPerSpan: minimumCells);

        await Assert.That(success).IsFalse();
        await Assert.That(mesh).IsNull();
        await Assert.That(failure?.Kind).IsEqualTo(NurbsMeshingFailureKind.GridLimit);
        await Assert.That(failure?.Cell).IsNull();
        await Assert.That(() => NurbsSurfaceTessellator.Tessellate(plane, [square], .01,
            minimumCells: minimumCells, maximumDivisionsPerSpan: minimumCells)).Throws<InvalidOperationException>();
    }

    private static (double Area, double ProjectedArea, double MinimumArea, int Against, Dictionary<(int A, int B), int> Edges)
        Measure(BSplineSurface surface, TrimmedNurbsMesh mesh)
    {
        var area = 0d;
        var projectedArea = 0d;
        var minimum = double.PositiveInfinity;
        var against = 0;
        var edges = new Dictionary<(int, int), int>();
        foreach (var (a, b, c) in mesh.Triangles)
        {
            var x = mesh.Vertices[a];
            var y = mesh.Vertices[b];
            var z = mesh.Vertices[c];
            var cross = y.Position.OffsetFrom(x.Position).Cross(z.Position.OffsetFrom(x.Position));
            area += cross.Length * .5;
            projectedArea += cross.Z * .5;
            minimum = Math.Min(minimum, cross.Length * .5);
            var u = (x.Parameters.X + y.Parameters.X + z.Parameters.X) / 3;
            var v = (x.Parameters.Y + y.Parameters.Y + z.Parameters.Y) / 3;
            var (_, du, dv) = surface.EvaluateWithDerivatives(u, v);
            if (du.Cross(dv).Dot(cross) < 0)
                against++;
            Count(a, b);
            Count(b, c);
            Count(c, a);
        }
        return (area, projectedArea, minimum, against, edges);

        void Count(int a, int b)
        {
            var key = a < b ? (a, b) : (b, a);
            edges[key] = edges.GetValueOrDefault(key) + 1;
        }
    }

    private static async Task AssertBoundaryChords(TrimmedNurbsMesh mesh, NurbsTrimVertex[][] loops,
        Dictionary<(int A, int B), int> edges)
    {
        var boundary = edges.Where(pair => pair.Value == 1).Select(pair => pair.Key).ToArray();
        var vertices = mesh.Vertices.Select(vertex => vertex.Position).ToHashSet();
        await Assert.That(loops.All(loop => loop.All(sample => vertices.Contains(sample.Position)))).IsTrue();
        var chords = loops.SelectMany(loop => Enumerable.Range(0, loop.Length).Select(i =>
            (loop[i].Position, loop[(i + 1) % loop.Length].Position))).ToArray();
        await Assert.That(boundary.All(edge => chords.Any(chord =>
            OnChord(mesh.Vertices[edge.A].Position, chord.Item1, chord.Item2) &&
            OnChord(mesh.Vertices[edge.B].Position, chord.Item1, chord.Item2)))).IsTrue();

        static bool OnChord(Point3d point, Point3d a, Point3d b)
        {
            var d = b.OffsetFrom(a);
            var position = point.OffsetFrom(a);
            var t = d.LengthSquared > 0 ? Math.Clamp(position.Dot(d) / d.LengthSquared, 0, 1) : 0;
            return position.Subtract(d.Scale(t)).Length < 1e-9;
        }
    }

    internal static BSplineSurface Plane() =>
        new(1, 1, [new(0, 0, 0), new(0, 10, 0), new(10, 0, 0), new(10, 10, 0)], [0, 0, 1, 1], [0, 0, 1, 1]);

    private static BSplineSurface QuarterTorus()
    {
        var w = Math.Sqrt(.5);
        (double X, double Y, double Weight)[] ring = [(1, 0, 1), (1, 1, w), (0, 1, 1)];
        (double R, double Z, double Weight)[] tube = [(7, 0, 1), (7, 2, w), (5, 2, 1)];
        var poles = (from u in ring from v in tube select new Point3d(u.X * v.R, u.Y * v.R, v.Z)).ToArray();
        var weights = (from u in ring from v in tube select u.Weight * v.Weight).ToArray();
        return new(2, 2, poles, [0, 0, 0, 1, 1, 1], [0, 0, 0, 1, 1, 1], weights);
    }

    private static BSplineSurface Dome()
    {
        double[] u = [0, 0, 0, 0, 1d / 3, 2d / 3, 1, 1, 1, 1];
        double[] v = [0, 0, 0, 0, .25, .5, .75, 1, 1, 1, 1];
        var poles = (from i in Enumerable.Range(0, 6)
            from j in Enumerable.Range(0, 7)
            let g = Greville(u, i)
            let angle = 1.5 * Math.PI * Greville(v, j)
            select new Point3d(10 * g * Math.Cos(angle), 10 * g * Math.Sin(angle), 6 * (1 - g * g))).ToArray();
        return new(3, 3, poles, u, v);

        static double Greville(double[] knots, int i) => (knots[i + 1] + knots[i + 2] + knots[i + 3]) / 3;
    }

    private static NurbsTrimVertex[] Circle(BSplineSurface surface, Point2d center, double radius, int count, bool reverse = false) =>
        Enumerable.Range(0, count).Select(i =>
        {
            var angle = (reverse ? -Math.Tau : Math.Tau) * i / count;
            return On(surface, new(center.X + radius * Math.Cos(angle), center.Y + radius * Math.Sin(angle)));
        }).ToArray();

    private static NurbsTrimVertex[] Domain(BSplineSurface surface, int count)
    {
        return [.. Side(i => new(i, 0)), .. Side(i => new(1, i)), .. Side(i => new(1 - i, 1)), .. Side(i => new(0, 1 - i))];

        IEnumerable<NurbsTrimVertex> Side(Func<double, Point2d> parameters) =>
            Enumerable.Range(0, count).Select(i => On(surface, parameters(i / (double)count)));
    }

    private static NurbsTrimVertex[] Polygon(BSplineSurface surface, params Point2d[] points) =>
        points.Select(uv => On(surface, uv)).ToArray();

    private static NurbsTrimVertex On(BSplineSurface surface, Point2d uv) => new(uv, surface.Evaluate(uv.X, uv.Y));

    private static Task<IReadOnlyDictionary<string, double[]>> ReadSolidCore() =>
        SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
}
