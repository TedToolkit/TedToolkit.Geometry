using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class SurfaceGridLimitParityTests
{
    // mesher/uv.rs::split checks the depth and interval caps before Limits::hold.
    [Test]
    public async Task Should_keep_the_native_line_cap_and_skip_probes_once_it_is_full()
    {
        var surface = new CountingSurface(new PlacedRevolutionSurface3d(new LineSegment3d(new(3, 0, 0), new(3, 0, 4)),
            default, new(0, 0, 1), Transform3d.Identity, profileParameterFirst: true));
        var native = await SolidCoreReference.ReadObservations("surface_grid_subdivision",
            "TEDTOOLKIT_SURFACE_GRID_SUBDIVISION_REFERENCE");
        var lines = SurfaceGridSubdivision.DivideForFace(surface, SurfaceParameterAxis.V,
            new(0, 0, 1, Math.Tau), new(1e-8), maximumIntervals: 10);
        await Assert.That(lines!.SequenceEqual(native["line-cap"])).IsTrue();
        // Nine failed midpoint probes share the left endpoint and read nine right endpoints.
        await Assert.That(surface.Calls).IsEqualTo(1 + 2 * 9);
    }

    [Test]
    public async Task Should_reserve_later_spans_and_keep_all_anchors_even_on_a_full_face_grid()
    {
        var surface = Plane();
        var domain = new Bounds2d(0, 0, 8, 1);
        double[] Lines(int intervals, params double[] anchors) => SurfaceGridSubdivision.DivideForFace(
            surface, SurfaceParameterAxis.U, domain, new(.01), 1, intervals, anchors)!;
        foreach (var cap in new[] { 0, 1, 2 })
            await Assert.That(Lines(cap).SequenceEqual([0d, 4, 8])).IsTrue();
        await Assert.That(Lines(4, 3, 5).SequenceEqual([0d, 1.5, 3, 5, 8])).IsTrue();
        await Assert.That(surface.Calls).IsEqualTo(4 * 2);
        foreach (var cap in new[] { 2, 3 })
            await Assert.That(Lines(cap, 3, 5).SequenceEqual([0d, 3, 5, 8])).IsTrue();
        await Assert.That(surface.Calls).IsEqualTo(4 * 2);

        await Assert.That(() => Lines(-1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => Lines(2, 4, 3)).Throws<ArgumentException>();
        await Assert.That(() => SurfaceGridSubdivision.Divide(surface, SurfaceParameterAxis.U,
            domain, new(.01), 1, int.MinValue)).Throws<ArgumentOutOfRangeException>();
        var direct = SurfaceGridSubdivision.Divide(surface, SurfaceParameterAxis.U, domain, new(.01), 1, int.MaxValue);
        await Assert.That(direct.ReachedLimit).IsFalse();
        await Assert.That(direct.Parameters.Length).IsEqualTo(9);
        await Assert.That(Lines(int.MaxValue).SequenceEqual(direct.Parameters)).IsTrue();
    }

    [Test]
    public async Task Should_skip_both_children_at_depth_twenty_and_finish_the_other_spans()
    {
        // Only the leftmost span exceeds the side limit at each depth.
        var surface = new CountingSurface(new BSplineSurface(1, 1,
            [default, new(0, 1, 0), new(.875, 0, 0), new(.875, 1, 0), new(1, 0, 0), new(1, 1, 0)],
            [0, 0, Math.ScaleB(1, -22), 1, 1], [0, 0, 1, 1]));
        var lines = SurfaceGridSubdivision.DivideForFace(surface, SurfaceParameterAxis.U,
            new(0, 0, 1, 1), new(.01), .5);
        var expected = Enumerable.Range(-20, 21).Select(i => Math.ScaleB(1, i)).Prepend(0d);
        await Assert.That(lines!.SequenceEqual(expected)).IsTrue();
        // The origin is read once. The 19 uncapped right spans use 20 lines and 3 probes per isocurve.
        await Assert.That(surface.Calls).IsEqualTo(1 + 5 * (20 + 3 * 19));
    }

    // mesher/division.rs::a_division_has_at_most_one_line_more_than_its_bound.
    [Test]
    public async Task Should_count_the_extra_line_on_both_torus_axes_before_thinning()
    {
        var w = Math.Sqrt(.5);
        var profile = new BSplineCurve(2,
            [new(7.5, 0, 0), new(7.5, 0, 1.5), new(6, 0, 1.5), new(4.5, 0, 1.5), new(4.5, 0, 0),
             new(4.5, 0, -1.5), new(6, 0, -1.5), new(7.5, 0, -1.5), new(7.5, 0, 0)],
            [0, 0, 0, .25, .25, .5, .5, .75, .75, 1, 1, 1], [1, w, 1, w, 1, w, 1, w, 1]);
        var torus = new PlacedRevolutionSurface3d(profile, default, new(0, 0, 1),
            Transform3d.Identity, profileParameterFirst: true);
        var division = new FaceGridDivision(torus, new(0, 0, 1, Math.Tau), new(1e-13), null,
            [new(0, 0), new(1, 0), new(1, Math.Tau)]);
        await Assert.That(division.Thinning.GetValueOrDefault()).IsEqualTo(new BrepFaceGridThinning(8193, 8193, 387, 387));
        foreach (var axis in new[] { SurfaceParameterAxis.U, SurfaceParameterAxis.V })
        {
            var lines = division.Lines(axis)!;
            await Assert.That(lines.Length).IsEqualTo(387);
            await Assert.That(lines[0]).IsEqualTo(0d);
            await Assert.That(lines[^1]).IsEqualTo(axis == SurfaceParameterAxis.U ? 1 : Math.Tau);
        }
    }

    // mesher/mod.rs refines aligned boundaries separately from the whole-box division.
    [Test]
    public async Task Should_zip_a_strip_with_more_aligned_intervals_than_the_face_budget()
    {
        const int spans = 8193;
        var side = Enumerable.Range(0, spans + 1);
        Point2d[] boundary = [.. side.Select(i => new Point2d(i, 0)), .. side.Reverse().Select(i => new Point2d(i, 1))];
        var surface = Plane();
        var division = new FaceGridDivision(surface, new(0, 0, spans, 1), new(.01), 1, boundary);
        var grid = division.CreateRectangularGrid(StructuredFaceGrid.TryCreate(boundary)!, 0)!;
        await Assert.That(grid.Interior).IsEmpty();
        await Assert.That(grid.Triangles.Length).IsEqualTo(2 * spans);
        await Assert.That(surface.Calls).IsEqualTo(5 * 5);
    }

    [Test]
    [Arguments("control", 20)]
    [Arguments("depth", 20)]
    [Arguments("intervals", 8191)]
    public async Task Should_keep_the_structured_ridge_and_report_its_remaining_sag(string name, int interior)
    {
        // Four straight trims. The single interior row at v=.5 is either a quadratic
        // needing 8192 intervals or a broken line with its peak at or beyond depth 20.
        var quadratic = name == "intervals";
        var middle = quadratic ? .5 : Math.ScaleB(1, name == "depth" ? -22 : -20);
        var tolerance = quadratic ? 3e-9 : 1e-8;
        double[] u = quadratic ? [0, 0, 0, 1, 1, 1] : [0, 0, middle, 1, 1];
        var surface = new SplineSurfaceRecord(quadratic ? 2 : 1, 1,
            [default, new(0, .5, 0), new(0, 1, 0),
             new(middle, 0, 0), new(middle, .5, .25), new(middle, 1, 0),
             new(1, 0, 0), new(1, .5, 0), new(1, 1, 0)], [.. u], [0, 0, .5, 1, 1], []);
        Coordinate3[] corners = [default, new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)];
        var edges = new EdgeRecord[4];
        var trims = new TrimRecord[4];
        for (var i = 0; i < corners.Length; i++)
        {
            var j = (i + 1) % corners.Length;
            var (a, b) = (corners[i], corners[j]);
            edges[i] = new(new SegmentRecord(a, b), 0, 1, i, j, false, null);
            trims[i] = new(i, null, false, new SplineCurve2dRecord(1, [new(a.X, a.Y), new(b.X, b.Y)], [0, 0, 1, 1]));
        }
        var body = new BrepRecord(BrepRecord.CurrentVersion, [.. corners.Select(p => new VertexRecord(p, null))],
            [.. edges], [new([.. trims])], [new(surface, [0], false, null)], [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
        var mesh = BrepTessellator.TessellateAll(body, new BrepTessellationOptions(tolerance)
        {
            UseStructuredFaceGrids = true, MaximumInteriorPointsPerFace = interior,
        });
        await Assert.That(mesh.Vertices.Length).IsEqualTo(4 + interior);
        await Assert.That(mesh.Triangles.Length).IsEqualTo(2 + 2 * interior);
        await Assert.That(mesh.EdgeVertices.All(edge => edge.Length == 2)).IsTrue();
        // Allow rounding in the spline evaluation on the unit sheet.
        await Assert.That(mesh.Vertices.Skip(4).Select((p, i) =>
        {
            var x = quadratic ? (i + 1) / 8192d : Math.ScaleB(1, i - 20);
            var z = quadratic ? .5 * x * (1 - x) : .25 * (1 - x) / (1 - middle);
            return Math.Abs(p.X - x) <= 1e-15 && Math.Abs(p.Y - .5) <= 1e-15 && Math.Abs(p.Z - z) <= 1e-15;
        }).All(match => match)).IsTrue();
        var report = mesh.FaceRefinementLimits.Single();
        await Assert.That(report.Reason).IsEqualTo(FaceRefinementLimitReason.PointBudget);
        await Assert.That(report.UnmeasuredSampleCount).IsEqualTo(0);
        await Assert.That(report.MaximumChordError).IsGreaterThan(tolerance);
    }

    private static CountingSurface Plane() => new(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)));

    private sealed class CountingSurface(ISurface3d surface) : ISurface3d
    {
        internal int Calls { get; private set; }

        public Point3d Evaluate(double u, double v) => surface.Evaluate(u, v);

        public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v)
        {
            Calls++;
            return surface.EvaluateWithDerivatives(u, v);
        }
    }
}
