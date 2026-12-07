using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class SurfaceChartRefinementTests
{
    [Test]
    public async Task Should_refine_a_saddle_with_a_hole_without_splitting_its_boundary()
    {
        const double tolerance = .02;
        var record = Saddle();
        var coarse = BrepTessellator.TessellateAll(record, Settings(tolerance, 0));
        var refined = BrepTessellator.TessellateAll(record, Settings(tolerance));
        var limit = coarse.FaceRefinementLimits.Single();
        await Assert.That(limit.Reason).IsEqualTo(FaceRefinementLimitReason.PointBudget);
        await Assert.That(limit.MaximumChordError).IsGreaterThan(tolerance);
        await Assert.That(limit.MaximumChordError).IsEqualTo(SampledError(coarse, SaddleHeight)).Within(1e-12);
        await Assert.That(refined.FaceRefinementLimits.IsEmpty).IsTrue();
        await Assert.That(refined.Triangles.Length).IsGreaterThan(coarse.Triangles.Length);
        await Assert.That(SampledError(refined, SaddleHeight)).IsLessThanOrEqualTo(tolerance + 1e-12);
        await Assert.That(refined.EdgeVertices.Select(edge => edge.Length).All(length => length == 2)).IsTrue();
        var measures = HollowCylinderTests.MeasureMesh(refined);
        await Assert.That(measures.OpenEdges).IsEqualTo(8);
        await Assert.That(measures.Euler).IsEqualTo(0);
        await Assert.That(measures.InvalidEdges).IsEqualTo(0);
        var native = await ReadSolidCore();
        await Assert.That(native["saddle-deviation"][0]).IsLessThanOrEqualTo(tolerance);
        await Assert.That(measures.Area).IsEqualTo(native["saddle"][5]).Within(.02);
        await Assert.That(measures.Euler).IsEqualTo((int)native["saddle"][4]);
        foreach (var triangle in refined.Triangles)
        {
            var corners = new[] { refined.Vertices[triangle.A], refined.Vertices[triangle.B], refined.Vertices[triangle.C] };
            var u = corners.Average(p => p.X) / 4;
            var v = corners.Average(p => p.Y) / 3;
            await Assert.That(u > .25 && u < .75 && v > .25 && v < .75).IsFalse();
        }
    }

    [Test]
    public async Task Should_keep_a_periodic_cylinder_closed_across_the_shared_seam()
    {
        var record = BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 5));
        var mesh = BrepTessellator.TessellateAll(record, Settings(.01));
        var measures = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(mesh.FaceRefinementLimits.IsEmpty).IsTrue();
        await Assert.That(measures.OpenEdges).IsEqualTo(0);
        await Assert.That(measures.InvalidEdges).IsEqualTo(0);
        var native = (await ReadSolidCore())["cylinder"];
        await Assert.That(measures.Area).IsEqualTo(native[5]).Within(.4);
        await Assert.That(measures.Volume).IsEqualTo(native[6]).Within(.5);
        var seam = mesh.EdgeVertices[record.Edges.IndexOf(record.Edges.Single(edge => edge.Curve is SegmentRecord))];
        await Assert.That(seam.Length).IsEqualTo(2);
        await Assert.That(mesh.Triangles.Count(t => Contains(t, seam[0]) && Contains(t, seam[^1]))).IsEqualTo(2);

        static bool Contains(MeshTriangle t, int point) => t.A == point || t.B == point || t.C == point;
    }

    [Test]
    public async Task Should_refine_a_trimmed_inflection_without_slivers()
    {
        const double tolerance = .5;
        var mesh = BrepTessellator.TessellateAll(InflectedTriangle(), Settings(tolerance));
        var geometry = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(mesh.FaceRefinementLimits.IsEmpty).IsTrue();
        await Assert.That(geometry.InvalidEdges).IsEqualTo(0);
        await Assert.That(geometry.OpenEdges).IsEqualTo(mesh.EdgeVertices.Sum(edge => edge.Length - 1));
        await Assert.That(geometry.Euler).IsEqualTo(1);
        var native = await ReadSolidCore();
        await Assert.That(native["inflection-deviation"][0]).IsLessThanOrEqualTo(tolerance);
        await Assert.That(geometry.Area).IsEqualTo(native["inflection"][5]).Within(.6);
        await Assert.That(geometry.Euler).IsEqualTo((int)native["inflection"][4]);
        await Assert.That(mesh.Vertices.Length).IsLessThan(1000);
        await Assert.That(SampledError(mesh, (x, _) =>
        {
            var u = x / 30;
            return 12 * u * (1 - u) * (1 - 2 * u);
        })).IsLessThanOrEqualTo(tolerance + 1e-12);
        foreach (var t in mesh.Triangles)
        {
            var a = mesh.Vertices[t.A];
            var b = mesh.Vertices[t.B];
            var c = mesh.Vertices[t.C];
            var area = Math.Abs((b.X - a.X) * (c.Y - a.Y) - (b.Y - a.Y) * (c.X - a.X));
            var longest = Math.Max(LengthSquared(a, b), Math.Max(LengthSquared(b, c), LengthSquared(c, a)));
            await Assert.That(area).IsGreaterThan(1e-6 * longest);
        }

        static double LengthSquared(Coordinate3 a, Coordinate3 b) =>
            (a.X - b.X) * (a.X - b.X) + (a.Y - b.Y) * (a.Y - b.Y);
    }

    [Test]
    public async Task Should_keep_an_apex_as_one_mesh_vertex_when_refining_a_cone()
    {
        var record = BrepConverter.ToRecord(BrepPrimitives.CreateCone(Frame3d.Identity, 3, 0, 5));
        var mesh = BrepTessellator.TessellateAll(record, Settings(.025));
        var measures = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(measures.OpenEdges).IsEqualTo(0);
        await Assert.That(measures.InvalidEdges).IsEqualTo(0);
        await Assert.That(measures.Euler).IsEqualTo(2);
        await Assert.That(measures.Volume).IsEqualTo(15 * Math.PI).Within(.8);
        await Assert.That(mesh.Vertices.Count(p => p.Z == 5)).IsEqualTo(1);
    }

    [Test]
    public async Task Should_refine_both_periods_of_a_torus_and_keep_its_mesh_closed()
    {
        var record = BrepConverter.ToRecord(BrepPrimitives.CreateTorus(Frame3d.Identity, 6, 1.5));
        var mesh = BrepTessellator.TessellateAll(record, Settings(.035));
        var geometry = HollowCylinderTests.MeasureMesh(mesh);
        var native = (await ReadSolidCore())["torus"];
        await Assert.That(mesh.FaceRefinementLimits.IsEmpty).IsTrue();
        await Assert.That(geometry.OpenEdges).IsEqualTo((int)native[2]);
        await Assert.That(geometry.InvalidEdges).IsEqualTo((int)native[3]);
        await Assert.That(geometry.Euler).IsEqualTo((int)native[4]);
        await Assert.That(geometry.Area).IsEqualTo(native[5]).Within(.02 * native[5]);
        await Assert.That(geometry.Volume).IsEqualTo(native[6]).Within(.02 * native[6]);
        await Assert.That(mesh.EdgeVertices.All(edge => edge[0] == edge[^1])).IsTrue();
    }

    [Test]
    public async Task Should_report_error_on_a_fixed_boundary_without_moving_its_vertices()
    {
        var record = Saddle();
        var vertex = record.Vertices[0];
        record = record with { Vertices = record.Vertices.SetItem(0, vertex with { Point = vertex.Point with { Z = .11 } }) };
        var mesh = BrepTessellator.TessellateAll(record, Settings(.02));
        var limit = mesh.FaceRefinementLimits.Single();
        await Assert.That(limit.Reason).IsEqualTo(FaceRefinementLimitReason.FixedBoundary);
        await Assert.That(limit.MaximumChordError).IsGreaterThan(.05);
        await Assert.That(mesh.Vertices[mesh.TopologicalVertices[0]!.Value].Z).IsEqualTo(.11);
        await Assert.That(mesh.EdgeVertices.All(edge => edge.Length == 2)).IsTrue();
    }

    [Test]
    public async Task Should_apply_the_length_target_and_angle_floor_to_interior_facets()
    {
        const double length = .9;
        const double chord = .25;
        const double angle = Math.PI / 24;
        var record = Saddle();
        var lengthOnly = BrepTessellator.TessellateAll(record,
            new BrepTessellationOptions(chord, maximumEdgeLength: length) { RefineSurfaceInterior = true });
        var mesh = BrepTessellator.TessellateAll(record,
            new BrepTessellationOptions(chord, angle, length) { RefineSurfaceInterior = true });
        await Assert.That(mesh.Triangles.Length).IsGreaterThan(lengthOnly.Triangles.Length);
        await Assert.That(mesh.FaceRefinementLimits.IsEmpty).IsTrue();
        foreach (var t in mesh.Triangles)
        {
            var a = mesh.Vertices[t.A];
            var b = mesh.Vertices[t.B];
            var c = mesh.Vertices[t.C];
            var x = (a.X + b.X + c.X) / 3;
            var y = (a.Y + b.Y + c.Y) / 3;
            var z = (a.Z + b.Z + c.Z) / 3;
            if (Math.Abs(SaddleHeight(x, y) - z) > chord * .001 + 1e-12)
            {
                var turn = Math.Max(NormalTurn(a, b), Math.Max(NormalTurn(b, c), NormalTurn(c, a)));
                await Assert.That(turn).IsLessThanOrEqualTo(angle + 1e-12);
            }
            await Assert.That(Distance(a, b)).IsLessThanOrEqualTo(1.5 * length + 1e-12);
            await Assert.That(Distance(b, c)).IsLessThanOrEqualTo(1.5 * length + 1e-12);
            await Assert.That(Distance(c, a)).IsLessThanOrEqualTo(1.5 * length + 1e-12);
        }

        static double NormalTurn(Coordinate3 a, Coordinate3 b)
        {
            var dot = 1 + (a.Y * b.Y + a.X * b.X) / 36;
            var al = double.Hypot(1, double.Hypot(a.X, a.Y) / 6);
            var bl = double.Hypot(1, double.Hypot(b.X, b.Y) / 6);
            return Math.Acos(Math.Clamp(dot / (al * bl), -1, 1));
        }

        static double Distance(Coordinate3 a, Coordinate3 b) =>
            double.Hypot(double.Hypot(b.X - a.X, b.Y - a.Y), b.Z - a.Z);
    }

    [Test]
    public async Task Should_seed_an_equilateral_metric_lattice_clear_of_the_outer_ring_and_hole()
    {
        var mesh = BrepTessellator.TessellateAll(LatticeSheet(), LatticeSettings());
        var interior = InteriorVertices(mesh);
        var candidates = LatticeCandidates().ToArray();
        var expected = SpacedSites(candidates, BoundaryVertices(mesh));
        var lattice = interior.Where(p => expected.Any(q => Distance(p, q) < 1e-10)).ToArray();
        await Assert.That(lattice.Length).IsEqualTo(expected.Count);
        await Assert.That(expected.All(p => lattice.Any(q => Distance(p, q) < 1e-10))).IsTrue();
        await Assert.That(lattice.Any(p => lattice.Count(q => Math.Abs(Distance(p, q) - 1) < 1e-10) == 6)).IsTrue();
        foreach (var point in lattice)
        {
            await Assert.That(Clearance(point)).IsGreaterThanOrEqualTo(.5 - 1e-10);
            await Assert.That(lattice.Any(other => other != point && Distance(point, other) < 1 - 1e-10)).IsFalse();
        }

        var native = await ReadSolidCore();
        var nativeSites = native["lattice-sites"].Chunk(2).Select(xy => new Coordinate3(xy[0], xy[1], 0)).ToArray();
        await Assert.That(lattice.Length).IsEqualTo(nativeSites.Length);
        await Assert.That(lattice.All(p => nativeSites.Any(q => Distance(p, q) < 1e-10))).IsTrue();
        var geometry = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(geometry.Area).IsEqualTo(96).Within(1e-10);
        await Assert.That(geometry.Area).IsEqualTo(native["lattice-sheet"][5]).Within(1e-10);
        await Assert.That(geometry.Euler).IsEqualTo((int)native["lattice-sheet"][4]);
        await Assert.That(geometry.OpenEdges).IsEqualTo(mesh.EdgeVertices.Sum(edge => edge.Length - 1));
        await Assert.That(geometry.InvalidEdges).IsEqualTo(0);
    }

    [Test]
    public async Task Should_reject_chart_seeds_that_are_too_close_in_model_space()
    {
        var record = LatticeSheet(skew: true);
        var boundary = BoundaryVertices(BrepTessellator.TessellateAll(record, LatticeSettings(0)));
        var awayFromBoundary = LatticeCandidates().Select(p => new Coordinate3(p.X + .6 * p.Y, .8 * p.Y, 0))
            .Where(p => boundary.All(q => Distance(p, q) >= .8)).ToArray();
        var expected = SpacedSites(awayFromBoundary, boundary);
        await Assert.That(expected.Count).IsGreaterThan(0);
        await Assert.That(expected.Count).IsLessThan(awayFromBoundary.Length);
        // A budget equal to the seed count isolates the initial sites from later adaptive insertions.
        var mesh = BrepTessellator.TessellateAll(record, LatticeSettings(expected.Count));
        var interior = InteriorVertices(mesh);
        await Assert.That(interior.Length).IsEqualTo(expected.Count);
        await Assert.That(expected.All(p => interior.Any(q => Distance(p, q) < 1e-10))).IsTrue();
        var native = await ReadSolidCore();
        var nativeSites = native["skew-lattice-sites"].Chunk(2)
            .Select(xy => new Coordinate3(xy[0] + .6 * xy[1], .8 * xy[1], 0)).ToArray();
        await Assert.That(interior.All(p => nativeSites.Any(q => Distance(p, q) < 1e-10))).IsTrue();
        var area = HollowCylinderTests.MeasureMesh(mesh).Area;
        await Assert.That(area).IsEqualTo(76.8).Within(1e-10);
        await Assert.That(area).IsEqualTo(native["skew-lattice-sheet"][5]).Within(1e-10);
    }

    [Test]
    public async Task Should_use_the_fastest_sampled_parameter_speed_for_the_lattice_on_a_saddle()
    {
        const double side = .5;
        var mesh = BrepTessellator.TessellateAll(Saddle(), new BrepTessellationOptions(.2, maximumEdgeLength: side)
        {
            RefineSurfaceInterior = true,
        });
        // On this bilinear support the speeds increase with V and U, respectively.
        var highSample = 2 * (8.5 / 9);
        var u = side / double.Hypot(4, highSample);
        var v = side * Math.Sqrt(3) / double.Hypot(3, highSample);
        var seed = new Coordinate3(4 * u, 3 * v, 2 * u * v);
        await Assert.That(InteriorVertices(mesh).Any(p => Distance(p, seed) < 1e-10 && Math.Abs(p.Z - seed.Z) < 1e-10)).IsTrue();
    }

    [Test]
    public async Task Should_use_the_point_budget_for_refinement_when_the_full_lattice_does_not_fit()
    {
        var record = LatticeSheet();
        var unrefined = BrepTessellator.TessellateAll(record, LatticeSettings(0));
        var limited = BrepTessellator.TessellateAll(record, LatticeSettings(1));
        await Assert.That(InteriorVertices(unrefined).Length).IsEqualTo(0);
        await Assert.That(InteriorVertices(limited).Length).IsEqualTo(1);
        await Assert.That(limited.FaceRefinementLimits.Single().Reason).IsEqualTo(FaceRefinementLimitReason.PointBudget);
        await Assert.That(limited.EdgeVertices.Length).IsEqualTo(unrefined.EdgeVertices.Length);
        await Assert.That(limited.EdgeVertices.Zip(unrefined.EdgeVertices).All(pair => pair.First.SequenceEqual(pair.Second))).IsTrue();
    }

    private static Coordinate3[] InteriorVertices(BrepMesh mesh)
    {
        var boundary = mesh.EdgeVertices.SelectMany(edge => edge).ToHashSet();
        return mesh.Vertices.Where((_, index) => !boundary.Contains(index)).ToArray();
    }

    private static Coordinate3[] BoundaryVertices(BrepMesh mesh) =>
        mesh.EdgeVertices.SelectMany(edge => edge).Distinct().Select(index => mesh.Vertices[index]).ToArray();

    private static IEnumerable<Coordinate3> LatticeCandidates()
    {
        var pitch = Math.Sqrt(3) / 2;
        for (var row = 1; row * pitch < 10; row++)
            for (var x = .5 * (row % 2); x < 10; x++)
            {
                var point = new Coordinate3(x, row * pitch, 0);
                if (Clearance(point) >= .5)
                    yield return point;
            }
    }

    private static List<Coordinate3> SpacedSites(IEnumerable<Coordinate3> candidates, Coordinate3[] boundary)
    {
        var result = new List<Coordinate3>();
        foreach (var p in candidates)
            if (boundary.All(q => Distance(p, q) >= .8) && result.All(q => Distance(p, q) >= .8))
                result.Add(p);
        return result;
    }

    private static double Clearance(Coordinate3 p)
    {
        var outsideHole = double.Hypot(Math.Max(0, Math.Max(4 - p.X, p.X - 6)),
            Math.Max(0, Math.Max(4 - p.Y, p.Y - 6)));
        var outer = Math.Min(Math.Min(p.X, 10 - p.X), Math.Min(p.Y, 10 - p.Y));
        return Math.Min(outsideHole, outer);
    }

    private static double Distance(Coordinate3 a, Coordinate3 b) => double.Hypot(a.X - b.X, a.Y - b.Y);

    private static BrepTessellationOptions LatticeSettings(int budget = 200_000) => new(.05, maximumEdgeLength: 1)
    {
        RefineSurfaceInterior = true,
        MaximumInteriorPointsPerFace = budget,
    };

    private static BrepTessellationOptions Settings(double tolerance, int budget = 200_000) => new(tolerance)
    {
        RefineSurfaceInterior = true,
        MaximumInteriorPointsPerFace = budget,
    };

    private static double SaddleHeight(double x, double y) => x * y / 6;

    private static Task<IReadOnlyDictionary<string, double[]>> ReadSolidCore() =>
        SolidCoreReference.ReadObservations("mesh_refinement", "TEDTOOLKIT_MESH_REFINEMENT_SOLIDCORE_REFERENCE");

    private static BrepRecord Saddle()
    {
        Coordinate2[] uv = [new(0, 0), new(1, 0), new(1, 1), new(0, 1), new(.25, .25), new(.25, .75), new(.75, .75), new(.75, .25)];
        var surface = new SplineSurfaceRecord(1, 1, [new(0, 0, 0), new(0, 3, 0), new(4, 0, 0), new(4, 3, 2)],
            [0, 0, 1, 1], [0, 0, 1, 1], []);
        return SheetWithHole(uv, new(surface, [0, 1], false, null), p => new(4 * p.X, 3 * p.Y, 2 * p.X * p.Y));
    }

    internal static BrepRecord LatticeSheet(bool skew = false)
    {
        Coordinate2[] xy = [new(0, 0), new(10, 0), new(10, 10), new(0, 10), new(4, 4), new(4, 6), new(6, 6), new(6, 4)];
        var cross = skew ? 24 : 0;
        var uv = xy.Select(p => new Coordinate2(p.X / 16, p.Y / (skew ? 40 : 32))).ToArray();
        var plane = new PlaneSurfaceRecord(default, new(16, 0, 0), new(cross, 32, 0));
        return SheetWithHole(uv, FaceRecord.FromPlane(plane, new(0, 0, 1, 1), [0, 1]), p => new(16 * p.X + cross * p.Y, 32 * p.Y, 0));
    }

    private static BrepRecord SheetWithHole(Coordinate2[] uv, FaceRecord face, Func<Coordinate2, Coordinate3> evaluate)
    {
        var vertices = uv.Select(p => new VertexRecord(evaluate(p), null)).ToArray();
        var edges = new EdgeRecord[8];
        var loops = new LoopRecord[2];
        for (var loop = 0; loop < 2; loop++)
        {
            var trims = new TrimRecord[4];
            for (var j = 0; j < 4; j++)
            {
                var a = 4 * loop + j;
                var b = 4 * loop + (j + 1) % 4;
                edges[a] = new(new SegmentRecord(vertices[a].Point, vertices[b].Point), 0, 1, a, b, false, null);
                trims[j] = new(a, null, false, new SplineCurve2dRecord(1, [uv[a], uv[b]], [0, 0, 1, 1]));
            }
            loops[loop] = new([.. trims]);
        }
        return new(BrepRecord.CurrentVersion, [.. vertices], [.. edges], [.. loops],
            [face], [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
    }

    private static BrepRecord InflectedTriangle()
    {
        Coordinate3[] points = [new(0, 0, 0), new(30, 0, 0), new(30, 10, 0)];
        var controls = new[] { 0d, 4, -4, 0 }.SelectMany((z, i) =>
            new[] { new Coordinate3(10 * i, 0, z), new Coordinate3(10 * i, 10, z) }).ToArray();
        var spline = new SplineSurfaceRecord(3, 1, [.. controls], [0, 0, 0, 0, 1, 1, 1, 1], [0, 0, 1, 1], []);
        var bottom = new SplineCurveRecord(3, [controls[0], controls[2], controls[4], controls[6]], spline.KnotsU, []);
        var diagonal = new SplineCurveRecord(3,
            [points[2], new(20, 20d / 3, -4), new(10, 10d / 3, 4), points[0]], spline.KnotsU, []);
        EdgeRecord[] edges = [new(bottom, 0, 1, 0, 1, false, null),
            new(new SegmentRecord(points[1], points[2]), 0, 1, 1, 2, false, null), new(diagonal, 0, 1, 2, 0, false, null)];
        Coordinate2[] uv = [new(0, 0), new(1, 0), new(1, 1)];
        var loop = new LoopRecord([.. Enumerable.Range(0, 3).Select(i =>
            new TrimRecord(i, null, false, new SplineCurve2dRecord(1, [uv[i], uv[(i + 1) % 3]], [0, 0, 1, 1])))]);
        return new(BrepRecord.CurrentVersion, [.. points.Select(p => new VertexRecord(p, null))], [.. edges], [loop],
            [new(spline, [0], false, null)], [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
    }

    private static double SampledError(BrepMesh mesh, Func<double, double, double> height)
    {
        var worst = 0d;
        foreach (var t in mesh.Triangles)
        {
            var a = mesh.Vertices[t.A];
            var b = mesh.Vertices[t.B];
            var c = mesh.Vertices[t.C];
            Measure((a.X + b.X + c.X) / 3, (a.Y + b.Y + c.Y) / 3, (a.Z + b.Z + c.Z) / 3);
            Measure((a.X + b.X) / 2, (a.Y + b.Y) / 2, (a.Z + b.Z) / 2);
            Measure((b.X + c.X) / 2, (b.Y + c.Y) / 2, (b.Z + c.Z) / 2);
            Measure((c.X + a.X) / 2, (c.Y + a.Y) / 2, (c.Z + a.Z) / 2);
        }
        return worst;

        void Measure(double x, double y, double z) => worst = Math.Max(worst, Math.Abs(height(x, y) - z));
    }
}
