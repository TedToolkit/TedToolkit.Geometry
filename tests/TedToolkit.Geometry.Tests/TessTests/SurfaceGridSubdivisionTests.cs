using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class SurfaceGridSubdivisionTests
{
    // solidcore-tess/src/mesher/uv.rs::a_lines_points_are_evaluated_once
    [Test]
    public async Task Should_evaluate_each_grid_line_once_across_splits_and_anchors()
    {
        var domain = new Bounds2d(0, 0, 1, Math.Tau);
        var surface = new CountingSurface(Revolve(3, 3));
        var lines = SurfaceGridSubdivision.Divide(surface, SurfaceParameterAxis.V, domain, new(.01), maximumLines: 10_000);
        await Assert.That(lines.ReachedLimit).IsFalse();
        await Assert.That(lines.Parameters.Length).IsEqualTo(65);

        // Five points per line and three interior probes on each of five isocurves per kept interval.
        // On this cylinder every rejected interval fails on its first isocurve.
        const int kept = 5 * 65 + 3 * 5 * 64;
        await Assert.That(surface.Calls).IsGreaterThanOrEqualTo(kept);
        await Assert.That(surface.Calls).IsLessThanOrEqualTo(kept + 3 * 63);

        var fresh = new CountingSurface(Revolve(3, 3));
        var refined = SurfaceGridSubdivision.Divide(fresh, SurfaceParameterAxis.V, domain, new(.01), maximumLines: 10_000,
            anchors: lines.Parameters.AsSpan()[1..^1]);
        await Assert.That(refined.ReachedLimit).IsFalse();
        await Assert.That(refined.Parameters.AsSpan().SequenceEqual(lines.Parameters.AsSpan())).IsTrue();
        await Assert.That(fresh.Calls).IsEqualTo(kept);
    }

    [Test]
    public async Task Should_stop_at_the_first_failed_midpoint_and_reserve_the_remaining_anchors()
    {
        var surface = new CountingSurface(Revolve(3, 3));
        var result = SurfaceGridSubdivision.Divide(surface, SurfaceParameterAxis.V, new(0, 0, 1, Math.Tau), new(.01),
            maximumLines: 4, anchors: [1, 2]);
        await Assert.That(result.ReachedLimit).IsTrue();
        await Assert.That(result.Parameters.AsSpan().SequenceEqual([0d, 1d, 2d, Math.Tau])).IsTrue();
        // Four line endpoints and three failed midpoints on the first isocurve.
        await Assert.That(surface.Calls).IsEqualTo(7);
    }

    [Test]
    public async Task Should_share_an_unmeasurable_anchor_without_retrying_its_samples()
    {
        var surface = new CountingSurface(Revolve(3, 3), (u, _) =>
        {
            if (u == .5)
                throw new ArithmeticException();
        });
        var result = SurfaceGridSubdivision.Divide(surface, SurfaceParameterAxis.U, new(0, 0, 1, Math.Tau), new(.01),
            maximumSideLength: .1, anchors: [.5]);
        await Assert.That(result.ReachedLimit).IsFalse();
        await Assert.That(result.Parameters.AsSpan().SequenceEqual([0d, .5, 1d])).IsTrue();
        await Assert.That(surface.Calls).IsEqualTo(3 * 5);
    }

    [Test]
    public async Task Should_propagate_cancellation_during_a_line_evaluation()
    {
        var surface = new CountingSurface(Revolve(3, 3), (_, v) =>
        {
            if (v == Math.PI)
                throw new OperationCanceledException();
        });
        await Assert.That(() => SurfaceGridSubdivision.Divide(surface, SurfaceParameterAxis.V, new(0, 0, 1, Math.Tau), new(.01)))
            .Throws<OperationCanceledException>();
    }

    [Test]
    [Arguments("cylinder-turn")]
    [Arguments("cylinder-axis")]
    [Arguments("cylinder-side")]
    [Arguments("cylinder-facet")]
    [Arguments("cylinder-coarse")]
    [Arguments("tiny-facet")]
    [Arguments("quarter-inside")]
    [Arguments("quarter-rounding")]
    [Arguments("exact-ends")]
    [Arguments("anchors")]
    public async Task Should_match_native_surface_grid_lines(string name)
    {
        ISurface3d surface = Revolve(3, 3);
        var domain = new Bounds2d(0, 0, 1, Math.Tau);
        var axis = SurfaceParameterAxis.V;
        var tolerance = new MeshTolerance(.01);
        double? length = null;
        double[] anchors = [];
        switch (name)
        {
            case "cylinder-axis":
                axis = SurfaceParameterAxis.U;
                break;
            case "cylinder-side":
                axis = SurfaceParameterAxis.U;
                length = .5;
                break;
            case "cylinder-facet":
                tolerance = new(.4, .23);
                break;
            case "cylinder-coarse":
                tolerance = new(100);
                break;
            case "tiny-facet":
                surface = Revolve(.0001, .0001);
                tolerance = new(.01, .05);
                break;
            case "quarter-inside":
            case "quarter-rounding":
                surface = QuarterCylinder();
                domain = new(0, name == "quarter-inside" ? 0 : -6.7e-13, 40, Math.PI / 2);
                tolerance = new(3);
                break;
            case "exact-ends":
                domain = new(0, -1.010485317689877, 1, 1.083909784703316);
                break;
            case "anchors":
                domain = new(0, 0, 1, Math.PI);
                tolerance = new(.08);
                length = .7;
                anchors = [.37, 1.1];
                break;
        }

        var result = SurfaceGridSubdivision.Divide(surface, axis, domain, tolerance, length, anchors: anchors);
        var expected = (await ReadNative())[name];
        await Assert.That(result.ReachedLimit).IsFalse();
        await Assert.That(result.Parameters.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < expected.Length; i++)
            await Assert.That(result.Parameters[i]).IsEqualTo(expected[i]).Within(2e-14);
        await Assert.That(result.Parameters[0]).IsEqualTo(axis == SurfaceParameterAxis.U ? domain.Min.X : domain.Min.Y);
        await Assert.That(result.Parameters[^1]).IsEqualTo(axis == SurfaceParameterAxis.U ? domain.Max.X : domain.Max.Y);
        foreach (var anchor in anchors)
            await Assert.That(result.Parameters.Contains(anchor)).IsTrue();
    }

    [Test]
    [Arguments("diagonal-saddle", 1, 1, .1, 0, 0)]
    [Arguments("side-saddle", 1, 0, .01, 0, 0)]
    [Arguments("length-saddle", 1, 0, .01, 0, .9)]
    [Arguments("pole-chord", .6, 1, .8, 0, 0)]
    [Arguments("pole-facet", .6, 1, .8, .4, 0)]
    public async Task Should_match_native_chord_and_normal_checks(string name, double u, double v, double chord, double angle, double length)
    {
        ISurface3d surface = name.StartsWith("pole", StringComparison.Ordinal) ? Revolve(0, 3) : Saddle();
        var actual = SurfaceGridSubdivision.IsSegmentFine(surface, default, new(u, v), new(chord, angle == 0 ? null : angle),
            length == 0 ? null : length);
        await Assert.That(actual).IsEqualTo((await ReadNative())[name][0] != 0);
    }

    [Test]
    public async Task Should_keep_the_line_budget_as_a_hard_limit()
    {
        var domain = new Bounds2d(0, 0, 1, Math.Tau);
        var result = SurfaceGridSubdivision.Divide(Revolve(3, 3), SurfaceParameterAxis.V, domain, new(1e-8), maximumLines: 10);
        var native = (await ReadNative())["line-cap"];
        await Assert.That(result.Parameters.Length).IsEqualTo(10);
        await Assert.That(native.Length - result.Parameters.Length).IsEqualTo(1);
        await Assert.That(result.Parameters[0]).IsEqualTo(0);
        await Assert.That(result.Parameters[^1]).IsEqualTo(Math.Tau);
        await Assert.That(result.ReachedLimit).IsTrue();
        await Assert.That(() => SurfaceGridSubdivision.Divide(Revolve(3, 3), SurfaceParameterAxis.V, domain,
            new(.01), maximumLines: 2, anchors: [.5])).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SurfaceGridSubdivision.Divide(Revolve(3, 3), SurfaceParameterAxis.V, domain,
            new(.01), anchors: [.5, .2])).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_thin_a_dense_grid_without_losing_endpoints()
    {
        var u = Enumerable.Range(0, 21).Select(i => i / 20d).ToArray();
        var v = Enumerable.Range(0, 11).Select(i => i / 10d).ToArray();
        await Assert.That(NurbsMeshGrid.Thin(ref u, ref v, 70)).IsTrue();
        await Assert.That(u.Length).IsEqualTo(11);
        await Assert.That(v.Length).IsEqualTo(6);
        await Assert.That(u[0] == 0 && u[^1] == 1 && v[0] == 0 && v[^1] == 1).IsTrue();
        await Assert.That(NurbsMeshGrid.Thin(ref u, ref v, 70)).IsFalse();
    }

    [Test]
    public async Task Should_preserve_a_hole_and_spatial_boundary_on_the_adaptive_grid()
    {
        var surface = Saddle();
        var outline = Sample([new(0, 0), new(1, 0), new(1, 1), new(0, 1)]);
        var hole = Sample([new(.21, .32), new(.21, .73), new(.65, .73), new(.65, .32)]);
        var mesh = NurbsSurfaceTessellator.TessellateAdaptive(surface, [outline, hole], new(.01, .35), maximumSideLength: .42);
        await Assert.That(mesh.RefinementLimitReached).IsFalse();
        await Assert.That(mesh.GridSize.U >= 4 && mesh.GridSize.V >= 4).IsTrue();
        var uses = new Dictionary<(int A, int B), int>();
        var area = 0d;
        foreach (var triangle in mesh.Triangles)
        {
            var a = mesh.Vertices[triangle.A].Parameters;
            var b = mesh.Vertices[triangle.B].Parameters;
            var c = mesh.Vertices[triangle.C].Parameters;
            var ab = b.OffsetFrom(a);
            var ac = c.OffsetFrom(a);
            area += (ab.X * ac.Y - ab.Y * ac.X) * .5;
            Count(triangle.A, triangle.B);
            Count(triangle.B, triangle.C);
            Count(triangle.C, triangle.A);
        }
        await Assert.That(area).IsEqualTo(1 - (.65 - .21) * (.73 - .32)).Within(2e-8);
        await Assert.That(uses.Values.All(count => count is 1 or 2)).IsTrue();
        var boundaryIndices = uses.Where(pair => pair.Value == 1).SelectMany(pair => new[] { pair.Key.A, pair.Key.B }).Distinct();
        foreach (var index in boundaryIndices)
        {
            var point = mesh.Vertices[index].Position;
            await Assert.That(IsOnLoop(outline, point) || IsOnLoop(hole, point)).IsTrue();
        }

        NurbsTrimVertex[] Sample(Point2d[] loop) => Array.ConvertAll(loop, uv => new NurbsTrimVertex(uv, surface.Evaluate(uv.X, uv.Y)));

        void Count(int a, int b)
        {
            var side = a < b ? (a, b) : (b, a);
            uses[side] = uses.GetValueOrDefault(side) + 1;
        }

        static bool IsOnLoop(NurbsTrimVertex[] loop, Point3d point)
        {
            for (var i = 0; i < loop.Length; i++)
            {
                var origin = loop[i].Position;
                var side = loop[(i + 1) % loop.Length].Position.OffsetFrom(origin);
                var fraction = point.OffsetFrom(origin).Dot(side) / side.LengthSquared;
                if (point.OffsetFrom(origin.Along(side, Math.Clamp(fraction, 0, 1))).Length <= 1e-9)
                    return true;
            }
            return false;
        }
    }

    private sealed class CountingSurface(ISurface3d surface, Action<double, double>? onRead = null) : ISurface3d
    {
        internal int Calls { get; private set; }

        public Point3d Evaluate(double u, double v) => surface.Evaluate(u, v);

        public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v)
        {
            Calls++;
            onRead?.Invoke(u, v);
            return surface.EvaluateWithDerivatives(u, v);
        }
    }

    private static PlacedRevolutionSurface3d Revolve(double startRadius, double endRadius) =>
        new(new LineSegment3d(new(startRadius, 0, 0), new(endRadius, 0, 4)),
            default, new(0, 0, 1), Transform3d.Identity, profileParameterFirst: true);

    private static BSplineSurface Saddle() => new(1, 1, [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 1)],
        [0, 0, 1, 1], [0, 0, 1, 1]);

    private static BSplineSurface QuarterCylinder()
    {
        var w = Math.Sqrt(.5);
        var q = Math.PI / 2;
        return new(1, 2, [new(1, 0, 0), new(1, 1, 0), new(0, 1, 0),
                new(1, 0, 40), new(1, 1, 40), new(0, 1, 40)],
            [0, 0, 40, 40], [0, 0, 0, q, q, q], [1, w, 1, 1, w, 1]);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("surface_grid_subdivision", "TEDTOOLKIT_SURFACE_GRID_SUBDIVISION_REFERENCE");
}
