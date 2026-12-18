using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class StructuredFaceGridTests
{
    [Test]
    [Arguments("single-center")]
    [Arguments("multi-cell")]
    [Arguments("dense-boundary")]
    [Arguments("reversed-rotated")]
    [Arguments("pole-side")]
    [Arguments("folded-grid")]
    [Arguments("strip-u")]
    [Arguments("strip-v")]
    [Arguments("strip-cross-sampled")]
    [Arguments("strip-exact")]
    [Arguments("strip-below")]
    [Arguments("strip-above")]
    [Arguments("pentagon")]
    [Arguments("backtracking-side")]
    public async Task Should_match_native_aligned_lines_interior_vertices_and_wound_triangles(string name)
    {
        var (boundary, u, v, alongU) = Case(name);
        var grid = StructuredFaceGrid.TryCreate(boundary);
        var expected = (await ReadNative())[name];
        await Assert.That(grid is not null).IsEqualTo(expected[0] == 1);
        if (grid is null)
            return;

        var index = 1;
        foreach (var axis in new[] { true, false })
        {
            var lines = grid.AlignedLines(axis);
            await Assert.That(lines?.Length ?? -1).IsEqualTo((int)expected[index++]);
            foreach (var line in lines ?? [])
                await Assert.That(line).IsEqualTo(expected[index++]).Within(2e-15);
        }
        var result = alongU is { } direction
            ? grid.Strip(direction) is { } strip ? new FaceChartGrid([], strip) : null
            : grid.Triangulate(u, v);
        await Assert.That(result?.Interior.Length ?? -1).IsEqualTo((int)expected[index++]);
        if (result is null)
            return;

        foreach (var point in result.Interior)
        {
            await Assert.That(point.X).IsEqualTo(expected[index++]);
            await Assert.That(point.Y).IsEqualTo(expected[index++]);
        }
        await Assert.That(result.Triangles.Length * 3).IsEqualTo(expected.Length - index);
        var uses = new Dictionary<(int, int), int>();
        Point2d[] chart = [.. boundary, .. result.Interior];
        var area = 0d;
        foreach (var (a, b, c) in result.Triangles)
        {
            await Assert.That(a).IsEqualTo((int)expected[index++]);
            await Assert.That(b).IsEqualTo((int)expected[index++]);
            await Assert.That(c).IsEqualTo((int)expected[index++]);
            var twiceArea = chart[b].OffsetFrom(chart[a]).Cross(chart[c].OffsetFrom(chart[a]));
            await Assert.That(twiceArea).IsGreaterThan(0);
            area += twiceArea * .5;
            Count(a, b);
            Count(b, c);
            Count(c, a);
        }
        await Assert.That(area).IsEqualTo(1).Within(1e-12);
        for (var i = 0; i < boundary.Length; i++)
            await Assert.That(uses[Key(i, (i + 1) % boundary.Length)]).IsEqualTo(1);
        await Assert.That(uses.Values.Count(use => use == 1)).IsEqualTo(boundary.Length);
        await Assert.That(uses.Values.All(use => use is 1 or 2)).IsTrue();

        void Count(int a, int b)
        {
            var key = Key(a, b);
            uses[key] = uses.GetValueOrDefault(key) + 1;
        }

        static (int, int) Key(int a, int b) => (Math.Min(a, b), Math.Max(a, b));
    }

    [Test]
    public async Task Should_match_native_thinning_when_only_one_axis_can_lose_lines()
    {
        var u = Enumerable.Range(0, 101).Select(i => (double)i).ToArray();
        double[] v = [0, 1];
        var expected = (await ReadNative())["thin"];

        await Assert.That(NurbsMeshGrid.Thin(ref u, ref v, 9)).IsTrue();
        await Assert.That(u.Length).IsEqualTo((int)expected[0]);
        var actual = u.Concat(v).ToArray();
        await Assert.That(actual.Length).IsEqualTo(expected.Length - 1);
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i + 1]);
    }

    [Test]
    public async Task Should_insert_the_native_midpoint_when_only_the_endpoints_are_present()
    {
        var expected = (await ReadNative())["midpoint"];
        var actual = StructuredFaceGrid.InteriorLines([2, 3], new(2, 3));
        await Assert.That(actual.SequenceEqual(expected)).IsTrue();
    }

    [Test]
    [Arguments(1)]
    [Arguments(4)]
    public async Task Should_only_divide_the_axis_before_refining_the_aligned_quarter_cylinder_rims(int axialSegments)
    {
        // mesher/tests.rs::a_face_is_divided_only_along_the_directions_its_layout_reads.
        // The side at chord .01 and extent 40 on this cylinder is 2.
        var cylinder = new PlacedRevolutionSurface3d(new LineSegment3d(new(3, 0, 0), new(3, 0, 4)),
            default, new(0, 0, 1), Transform3d.Identity, profileParameterFirst: true);
        var surface = new CountingSurface(cylinder);
        const double q = Math.PI / 2;
        var boundary = new List<Point2d>();
        for (var i = 0; i < axialSegments; i++)
            boundary.Add(new((double)i / axialSegments, 0));
        for (var i = 0; i < 12; i++)
            boundary.Add(new(1, i * q / 12));
        for (var i = 0; i < axialSegments; i++)
            boundary.Add(new(1 - (double)i / axialSegments, q));
        for (var i = 0; i < 12; i++)
            boundary.Add(new(0, q - i * q / 12));

        var division = new FaceGridDivision(surface, new(0, 0, 1, q), new(.01), 2, boundary);
        await Assert.That(division.Thinning).IsNull();
        await Assert.That(surface.Calls).IsEqualTo(Reads(3));
        var grid = division.CreateRectangularGrid(StructuredFaceGrid.TryCreate([.. boundary])!, 150_000);
        await Assert.That(grid!.Interior.Length).IsEqualTo(axialSegments == 1 ? 11 : 33);
        // The unanchored axial lines are reused for one segment. Four segments supply anchors.
        await Assert.That(surface.Calls).IsEqualTo(Reads(3) + Reads(13) + (axialSegments == 1 ? 0 : Reads(5)));
    }

    [Test]
    [Arguments(1, 18)]
    [Arguments(2, 19)]
    public async Task Should_only_force_the_opposite_direction_above_the_safe_line_count(int stretched, int lines)
    {
        // The first one or two unit intervals are 1.5 units long in space, all others are 1.
        // There are exactly 18 or 19 U lines after bisection. 18 * (8192 + 1) <= 150000.
        var x = stretched * 1.5;
        var end = 16 + stretched * .5;
        var plane = new BSplineSurface(1, 1,
            [new(0, 0, 0), new(0, 16, 0), new(x, 0, 0), new(x, 16, 0), new(end, 0, 0), new(end, 16, 0)],
            [0, 0, stretched, 16, 16], [0, 0, 16, 16]);
        var surface = new CountingSurface(plane);
        var division = new FaceGridDivision(surface, new(0, 0, 16, 16), new(.01), 1,
            [new(0, 0), new(0, 16), new(16, 16), new(16, 0)]);
        await Assert.That(division.Thinning).IsNull();
        await Assert.That(surface.Calls).IsEqualTo(Reads(lines) + (lines == 18 ? 0 : Reads(17)));
        await Assert.That(division.Lines(SurfaceParameterAxis.U)!.Length).IsEqualTo(lines);
        await Assert.That(division.Lines(SurfaceParameterAxis.V)!.Length).IsEqualTo(17);
        await Assert.That(surface.Calls).IsEqualTo(Reads(lines) + Reads(17));
    }

    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_report_the_same_thinning_and_retain_the_same_lines_in_either_order(bool alongU)
    {
        // mesher/division.rs::a_division_is_as_both_directions_divided_and_thinned.
        var surface = new CountingSurface(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)));
        Point2d[] boundary = alongU
            ? [new(0, 0), new(256, 0), new(512, 0)]
            : [new(0, 0), new(0, 256), new(0, 512)];
        var division = new FaceGridDivision(surface, new(0, 0, 512, 512), new(.01), 1, boundary);
        await Assert.That(surface.FirstEnd).IsEqualTo(alongU ? new Point2d(0, 512) : new Point2d(512, 0));
        await Assert.That(division.Thinning.GetValueOrDefault()).IsEqualTo(new BrepFaceGridThinning(513, 513, 387, 387));
        var expected = Enumerable.Range(0, 387).Select(i => (double)(i * 512 / 386));
        await Assert.That(division.Lines(SurfaceParameterAxis.U)!.SequenceEqual(expected)).IsTrue();
        await Assert.That(division.Lines(SurfaceParameterAxis.V)!.SequenceEqual(expected)).IsTrue();
        await Assert.That(surface.Calls).IsEqualTo(2 * Reads(513));
    }

    [Test]
    public async Task Should_propagate_cancellation_and_reuse_a_completed_axis_refusal()
    {
        var surface = new CountingSurface(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)));
        var division = new FaceGridDivision(surface, new(0, 0, 8192, 1), new(.01), 1,
            [new(0, 0), new(8192, 0), new(8192, 1), new(0, 1)]);
        await Assert.That(surface.Calls).IsEqualTo(Reads(2));
        surface.Cancel = true;
        await Assert.That(() => division.Lines(SurfaceParameterAxis.U)).Throws<OperationCanceledException>();
        surface.Cancel = false;
        // division.rs::a_division_has_at_most_one_line_more_than_its_bound.
        // The 8192 unit intervals require 8193 lines.
        var lines = division.Lines(SurfaceParameterAxis.U)!;
        await Assert.That(lines.SequenceEqual(Enumerable.Range(0, 8193).Select(i => (double)i))).IsTrue();
        var calls = surface.Calls;
        await Assert.That(ReferenceEquals(lines, division.Lines(SurfaceParameterAxis.U))).IsTrue();
        await Assert.That(surface.Calls).IsEqualTo(calls);
        await Assert.That(division.Thinning).IsNull();

        // A two-unit interval without a representable midpoint still refuses.
        const double start = 9007199254740992d;
        var end = Math.BitIncrement(start);
        division = new(surface, new(start, 0, end, 1), new(.01), 1,
            [new(start, 0), new(end, 0), new(end, 1), new(start, 1)]);
        await Assert.That(division.Lines(SurfaceParameterAxis.U)).IsNull();
        calls = surface.Calls;
        await Assert.That(division.Lines(SurfaceParameterAxis.U)).IsNull();
        await Assert.That(surface.Calls).IsEqualTo(calls);
        await Assert.That(division.Thinning).IsNull();
    }

    // Public output measured before introducing lazy face divisions. The shared edge sampler
    // chooses 16 segments per rim, while the native layout test supplies 12 directly.
    [Test]
    [Arguments(2d, 322, 640)]
    [Arguments(1d, 405, 806)]
    [Arguments(0d, 36, 68)]
    public async Task Should_keep_the_closed_quarter_cylinder_and_its_trim_samples(double side, int vertices, int triangles)
    {
        var record = BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 4, 0, 90));
        var options = new BrepTessellationOptions(.01, maximumEdgeLength: side > 0 ? side : null) { UseStructuredFaceGrids = true };
        var mesh = BrepTessellator.Tessellate(record, options);
        int[] segments = side switch
        {
            2 => [16, 16, 2, 2, 2, 2, 2, 2, 2],
            1 => [16, 16, 3, 4, 4, 4, 3, 4, 4],
            _ => [16, 16, 1, 1, 1, 1, 1, 1, 1],
        };
        await Assert.That(mesh.EdgeVertices.Select(e => e.Length - 1).SequenceEqual(segments)).IsTrue();
        await Assert.That(mesh.Vertices.Length).IsEqualTo(vertices);
        await Assert.That(mesh.Triangles.Length).IsEqualTo(triangles);
        await Assert.That(mesh.FaceRefinementLimits).IsEmpty();
        var measure = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(measure.OpenEdges).IsEqualTo(0);
        await Assert.That(measure.InvalidEdges).IsEqualTo(0);
        await Assert.That(measure.Euler).IsEqualTo(2);
    }

    [Test]
    public async Task Should_use_the_boundary_alone_on_an_unsized_plane()
    {
        var record = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 4, 4));
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.01) { UseStructuredFaceGrids = true });
        await Assert.That(mesh.Vertices.Length).IsEqualTo(4);
        await Assert.That(mesh.Triangles.Length).IsEqualTo(2);
        await Assert.That(mesh.FaceRefinementLimits).IsEmpty();
    }

    // Five isocurves. All rejected intervals in these charts stop at the endpoint length test.
    private static int Reads(int lines) => 5 * lines + 15 * (lines - 1);

    private sealed class CountingSurface(ISurface3d surface) : ISurface3d
    {
        internal int Calls { get; private set; }
        internal Point2d FirstEnd { get; private set; }
        internal bool Cancel { get; set; }

        public Point3d Evaluate(double u, double v) => surface.Evaluate(u, v);

        public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v)
        {
            if (Cancel)
                throw new OperationCanceledException();
            if (++Calls == 2)
                FirstEnd = new(u, v);
            return surface.EvaluateWithDerivatives(u, v);
        }
    }

    [Test]
    [Arguments(200_000)]
    [Arguments(0)]
    public async Task Should_keep_each_edge_shared_on_a_closed_cylindrical_sector(int budget)
    {
        var body = BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 4, 0, 90);
        var record = BrepConverter.ToRecord(body);
        var wall = Enumerable.Range(0, body.Faces.Length).Single(i => !SurfaceMeshSizing.IsPlanar(body.GetFace(new(i))));
        var options = new BrepTessellationOptions(.02, maximumEdgeLength: .9)
        {
            UseStructuredFaceGrids = true,
            IncludeCornerNormals = true,
            MaximumInteriorPointsPerFace = budget,
        };

        var mesh = BrepTessellator.Tessellate(record, options);
        var measure = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(measure.OpenEdges).IsEqualTo(0);
        await Assert.That(measure.InvalidEdges).IsEqualTo(0);
        await Assert.That(measure.Euler).IsEqualTo(2);
        await Assert.That(mesh.CornerNormals.Length).IsEqualTo(mesh.Triangles.Length);
        var boundary = mesh.EdgeVertices.SelectMany(edge => edge).ToHashSet();
        var wallTriangles = mesh.Triangles.Where(t => t.Face == wall).ToArray();
        var hasInterior = wallTriangles.Any(t => !boundary.Contains(t.A) || !boundary.Contains(t.B) || !boundary.Contains(t.C));
        await Assert.That(hasInterior).IsEqualTo(budget > 0);
        foreach (var edge in mesh.EdgeVertices)
        {
            for (var i = 1; i < edge.Length; i++)
            {
                var a = edge[i - 1];
                var b = edge[i];
                var owners = mesh.Triangles.Where(t => Contains(t, a) && Contains(t, b)).Select(t => t.Face).ToArray();
                await Assert.That(owners.Length).IsEqualTo(2);
                await Assert.That(owners[0]).IsNotEqualTo(owners[1]);
            }
        }

        static bool Contains(MeshTriangle t, int index) => t.A == index || t.B == index || t.C == index;
    }

    [Test]
    public async Task Should_preserve_the_quality_mesh_when_structured_faces_are_requested()
    {
        var record = BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 4, 0, 90));
        var baseline = BrepTessellator.Tessellate(record, new BrepTessellationOptions(.06) { RefineSurfaceInterior = true });
        var selected = BrepTessellator.Tessellate(record, new BrepTessellationOptions(.06)
        {
            RefineSurfaceInterior = true,
            UseStructuredFaceGrids = true,
        });

        await Assert.That(selected.Vertices.SequenceEqual(baseline.Vertices)).IsTrue();
        await Assert.That(selected.Triangles.SequenceEqual(baseline.Triangles)).IsTrue();
    }

    private static (Point2d[] Boundary, double[] U, double[] V, bool? AlongU) Case(string name)
    {
        Point2d[] pole = [new(0, 0), new(.5, 0), new(1, 0), new(1, 1), new(0, 1)];
        Point2d[] strip = [new(0, 0), new(.25, 0), new(.5, 0), new(.75, 0), new(1, 0),
            new(1, 1), new(.5, 1), new(0, 1)];
        return name switch
        {
            "single-center" => (Square(1), [.5], [.5], null),
            "multi-cell" => (Square(5), [.3, .6], [.2, .4, .8], null),
            "dense-boundary" => (Square(13), [.5], [.1, .9], null),
            "reversed-rotated" => (Square(5).Skip(2).Concat(Square(5).Take(2)).Reverse().ToArray(), [.3, .6], [.2, .4, .8], null),
            "pole-side" => (pole, [.5], [.5], null),
            "folded-grid" => (pole, [.5], [1], null),
            "strip-u" => (strip, [], [], true),
            "strip-v" => (strip.Reverse().Select(p => new Point2d(p.Y, p.X)).ToArray(), [], [], false),
            "strip-cross-sampled" => (strip, [], [], false),
            "strip-exact" => (Parallel(0), [], [], true),
            "strip-below" => (Parallel(-1e-14), [], [], true),
            "strip-above" => (Parallel(1e-14), [], [], true),
            "pentagon" => ([new(0, 0), new(1, 0), new(1, .5), new(.5, 1), new(0, 1)], [], [], null),
            "backtracking-side" => ([new(0, 0), new(.6, 0), new(.5, 0), new(1, 0), new(1, 1), new(0, 1)], [], [], null),
            _ => throw new ArgumentException("Unknown reference case.", nameof(name)),
        };

        static Point2d[] Square(int k)
        {
            var points = new Point2d[4 * k];
            for (var i = 0; i < k; i++)
            {
                var t = (double)i / k;
                points[i] = new(t, 0);
                points[k + i] = new(1, t);
                points[2 * k + i] = new(1 - t, 1);
                points[3 * k + i] = new(0, 1 - t);
            }
            return points;
        }

        static Point2d[] Parallel(double offset) =>
            [.. Enumerable.Range(0, 6).Select(i => new Point2d(i / 5d, 0)),
             .. Enumerable.Range(0, 6).Reverse().Select(i => new Point2d(i / 5d + (i is > 0 and < 5 ? offset : 0), 1))];
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("structured_face_grid", "TEDTOOLKIT_STRUCTURED_FACE_GRID_REFERENCE");
}
