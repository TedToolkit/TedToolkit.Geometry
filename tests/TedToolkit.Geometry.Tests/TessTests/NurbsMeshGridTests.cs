using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class NurbsMeshGridTests
{
    [Test]
    [Arguments("bumpy-u", SurfaceParameterAxis.U, .01, double.PositiveInfinity, 64)]
    [Arguments("bumpy-v", SurfaceParameterAxis.V, .01, double.PositiveInfinity, 64)]
    [Arguments("capped-u", SurfaceParameterAxis.U, .0001, double.PositiveInfinity, 3)]
    [Arguments("stepped-v", SurfaceParameterAxis.V, 10d, .04, 64)]
    public async Task Should_match_pinned_knot_span_lines(string key, SurfaceParameterAxis axis, double tolerance, double step, int cap)
    {
        var surface = BumpyPatch();
        var lines = NurbsMeshGrid.EstimateLines(surface, axis, tolerance, step, cap);
        var expected = (await ReadSolidCore())[$"nurbs-grid-{key}"];
        await Assert.That(lines.CappedSpans).IsEqualTo((int)expected[0]);
        await Assert.That(lines.Parameters.Length).IsEqualTo(expected.Length - 1);
        for (var i = 0; i < lines.Parameters.Length; i++)
            await Assert.That(lines.Parameters[i]).IsEqualTo(expected[i + 1]).Within(1e-14);
    }

    [Test]
    public async Task Should_bound_a_polynomial_grid_by_its_second_derivative_control_net()
    {
        var surface = BumpyPatch();
        const double tolerance = .01;
        await Assert.That(Worst(tolerance)).IsLessThanOrEqualTo(2 * tolerance);
        await Assert.That(Worst(16 * tolerance)).IsGreaterThan(2 * tolerance);

        double Worst(double chord)
        {
            var u = NurbsMeshGrid.EstimateLines(surface, SurfaceParameterAxis.U, chord).Parameters;
            var v = NurbsMeshGrid.EstimateLines(surface, SurfaceParameterAxis.V, chord).Parameters;
            var worst = 0d;
            for (var i = 0; i < u.Length - 1; i++)
                for (var j = 0; j < v.Length - 1; j++)
                {
                    var low = surface.Evaluate(u[i], v[j]).Midpoint(surface.Evaluate(u[i], v[j + 1]));
                    var high = surface.Evaluate(u[i + 1], v[j]).Midpoint(surface.Evaluate(u[i + 1], v[j + 1]));
                    var exact = surface.Evaluate((u[i] + u[i + 1]) * .5, (v[j] + v[j + 1]) * .5);
                    worst = Math.Max(worst, low.Midpoint(high).OffsetFrom(exact).Length);
                }
            return worst;
        }
    }

    [Test]
    [Arguments("rational", .025, 4, 2)]
    [Arguments("twist", .04, 2, 64)]
    [Arguments("window", .08, 8, 64)]
    public async Task Should_refine_edges_and_both_diagonals_to_the_measured_tolerance(string key, double tolerance, int cells, int cap)
    {
        var surface = key switch
        {
            "rational" => QuarterCylinder(),
            "twist" => new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 1)],
                [0, 0, 1, 1], [0, 0, 1, 1]),
            _ => BumpyPatch(),
        };
        Bounds2d? window = key == "window" ? new Bounds2d(.19, .24, .71, .78) : null;
        var grid = NurbsMeshGrid.Create(surface, tolerance, window, cells, cap);
        var want = (await ReadSolidCore())[$"nurbs-grid-{key}"];
        var u = grid.ParametersU;
        var v = grid.ParametersV;
        await Assert.That(u.Length).IsEqualTo((int)want[0]);
        await Assert.That(v.Length).IsEqualTo((int)want[1]);
        await Assert.That(grid.CappedSpans).IsEqualTo((int)want[2]);
        await Assert.That(grid.RefinedLines).IsEqualTo((int)want[3]);
        await Assert.That(grid.RefinementLimitReached).IsFalse();
        if (window is { } bounds)
        {
            var initialU = NurbsMeshGrid.EstimateLines(surface, SurfaceParameterAxis.U, tolerance, bounds.Width / cells, cap).Parameters;
            var initialV = NurbsMeshGrid.EstimateLines(surface, SurfaceParameterAxis.V, tolerance, bounds.Height / cells, cap).Parameters;
            await Assert.That(u[0]).IsEqualTo(initialU.Last(value => value <= bounds.Min.X));
            await Assert.That(u[^1]).IsEqualTo(initialU.First(value => value >= bounds.Max.X));
            await Assert.That(v[0]).IsEqualTo(initialV.Last(value => value <= bounds.Min.Y));
            await Assert.That(v[^1]).IsEqualTo(initialV.First(value => value >= bounds.Max.Y));
        }

        var largest = 0d;
        for (var i = 0; i < u.Length - 1; i++)
            for (var j = 0; j < v.Length - 1; j++)
            {
                var midU = (u[i] + u[i + 1]) * .5;
                var midV = (v[j] + v[j + 1]) * .5;
                var a = surface.Evaluate(u[i], v[j]);
                var b = surface.Evaluate(u[i + 1], v[j]);
                var c = surface.Evaluate(u[i + 1], v[j + 1]);
                var d = surface.Evaluate(u[i], v[j + 1]);
                var center = surface.Evaluate(midU, midV);
                Check(a, c, center);
                Check(b, d, center);
                Check(a, b, surface.Evaluate(midU, v[j]));
                Check(d, c, surface.Evaluate(midU, v[j + 1]));
                Check(a, d, surface.Evaluate(u[i], midV));
                Check(b, c, surface.Evaluate(u[i + 1], midV));
            }
        await Assert.That(largest).IsLessThanOrEqualTo(.75 * tolerance + 1e-12);

        void Check(Point3d a, Point3d b, Point3d at) =>
            largest = Math.Max(largest, a.Midpoint(b).OffsetFrom(at).Length);
    }

    [Test]
    public async Task Should_keep_local_rational_rows_finite_when_the_active_weights_are_small()
    {
        var surface = new BSplineSurface(1, 1, [new(1, 2, 3), new(1, 4, 4), new(3, 2, 4), new(3, 4, 6)],
            [0, 0, 1, 1], [0, 0, 1, 1], [1e-280, 2e-280, 1e280, 1e280]);
        double[] v = [0, .25, .5, 1];
        var sampler = new SplineGridRows(surface, v);
        var result = new Point3d[v.Length];
        foreach (var u in new[] { 0d, .3, 1 })
        {
            sampler.Evaluate(u, result);
            for (var j = 0; j < v.Length; j++)
            {
                var t = v[j];
                var expected = u == 0 ? new Point3d(1, (2 + 6 * t) / (1 + t), (3 + 5 * t) / (1 + t))
                    : new Point3d(3, 2 + 2 * t, 4 + 2 * t);
                await Assert.That(result[j].OffsetFrom(expected).Length).IsLessThan(1e-13);
            }
        }
    }

    [Test]
    public async Task Should_report_that_subdivision_hit_its_round_limit()
    {
        var surface = QuarterCylinder();
        var grid = NurbsMeshGrid.Create(surface, 1e-15, minimumCells: 1, maximumDivisionsPerSpan: 1);
        await Assert.That(grid.RefinementLimitReached).IsTrue();
        await Assert.That(grid.CappedSpans).IsEqualTo(1);
        await Assert.That(grid.RefinedLines).IsGreaterThan(0);
    }

    internal static BSplineSurface BumpyPatch()
    {
        var controls = (from i in Enumerable.Range(0, 12)
            from j in Enumerable.Range(0, 12)
            select new Point3d(10d * i / 11, 10d * j / 11, 2 * Math.Sin(i * 1.3) * Math.Cos(j * .9))).ToArray();
        double[] knots = [0, 0, 0, .. Enumerable.Range(0, 10).Select(i => i / 9d), 1, 1, 1];
        return new(3, 3, controls, knots, knots);
    }

    internal static BSplineSurface QuarterCylinder()
    {
        var w = Math.Sqrt(.5);
        return new(2, 1, [new(5, 0, 0), new(5, 0, 10), new(5, 5, 0), new(5, 5, 10), new(0, 5, 0), new(0, 5, 10)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], [1, 1, w, w, 1, 1]);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadSolidCore() =>
        SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
}
