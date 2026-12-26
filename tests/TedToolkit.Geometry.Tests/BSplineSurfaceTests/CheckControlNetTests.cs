namespace TedToolkit.Geometry.Tests;

internal sealed class CheckControlNetTests
{
    /// <summary>Compares both knot axes at a shared knot and on either side of a full break.</summary>
    [Test]
    [Arguments(0, null)]
    [Arguments(1, null)]
    [Arguments(2, null)]
    [Arguments(3, null)]
    [Arguments(4, SplineKnotSide.Left)]
    [Arguments(5, SplineKnotSide.Right)]
    [Arguments(6, null)]
    public async Task Should_find_the_same_collapsed_knot_spans_as_solidcore(int scenario, SplineKnotSide? side)
    {
        var native = (await CurvatureSampleReference.Read())[$"spline-surface-control-pole-{scenario}"];
        double[] bezier = [0, 0, 0, 1, 1, 1];
        double[] fixedKnots = scenario < 3 ? [0, 0, 0, .5, 1, 1, 1] : [0, 0, 0, .5, .5, .5, 1, 1, 1];
        var count = fixedKnots.Length - 3;
        for (var direction = 0; direction < 2; direction++)
        {
            var alongU = direction == 0;
            var points = new Point3d[count * 3];
            for (var i = 0; i < count; i++)
                for (var j = 0; j < 3; j++)
                {
                    var collapse = scenario switch
                    {
                        1 => i is 1 or 2,
                        2 => i == 1 || i == 2 && j != 0,
                        4 => i == 2,
                        5 => i == 3,
                        _ => false,
                    };
                    points[alongU ? 3 * i + j : count * j + i] = collapse
                        ? new(1.5, 1, 0) : new(scenario == 6 && i == 4 ? 3 : i, j, 0);
                }
            var (u, v) = alongU ? (fixedKnots, bezier) : (bezier, fixedKnots);
            var homogeneous = new HomogeneousBSplineSurface(2, 2,
                Array.ConvertAll(points, point => HomogeneousPoint3d.FromCartesian(point, .5)), u, v);
            var pole = homogeneous.FindInternalControlNetPole();

            await Assert.That(pole.HasValue).IsEqualTo(native[direction] != 0);
            if (pole is { } span)
                await Assert.That(span).IsEqualTo(new SplineSurfaceControlPole(alongU ? SurfaceParameterAxis.U : SurfaceParameterAxis.V,
                    .5, new(0, 1), side));
            if (scenario < 3)
            {
                var ordinary = new BSplineSurface(2, 2, points, u, v);
                await Assert.That(ordinary.FindInternalControlNetPole()).IsEqualTo(pole);
                if (pole.HasValue)
                    await Assert.That(ordinary.CheckControlNet()).IsEqualTo(SplineSurfaceControlNetIssues.InternalPole);
            }
        }
    }

    /// <summary>Compares turning directions through a short step and around a closed control line.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    public async Task Should_keep_real_reversals_and_skip_steps_within_rounding(int scenario)
    {
        var native = (await CurvatureSampleReference.Read())[$"spline-surface-control-grid-{scenario}"];
        double[] line = scenario switch
        {
            1 => [0, 1, 2, 0],
            2 => [0, 1, double.BitIncrement(1), 0],
            3 => [8192, double.BitIncrement(8192), 8192, double.BitIncrement(8192)],
            _ => [0, 1, 2, 3],
        };
        var closed = scenario == 4;
        var rows = new Point3d[8];
        var columns = new Point3d[8];
        for (var i = 0; i < line.Length; i++)
        {
            rows[i] = columns[2 * i] = new(line[i], 0, 0);
            rows[i + 4] = columns[2 * i + 1] = new(i, 1, 0);
        }
        await Assert.That(SplineSurfaceControlNetValidation.GridReverses(rows, 4, false, closed, default)).IsEqualTo(native[0] != 0);
        await Assert.That(SplineSurfaceControlNetValidation.GridReverses(columns, 2, closed, false, default)).IsEqualTo(native[1] != 0);
    }

    /// <summary>Compares the ordered native spline tests and their dispatch from a sheet's face check.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    public async Task Should_report_the_same_spline_control_net_issue_as_solidcore(int scenario)
    {
        var native = (await CurvatureSampleReference.Read())[$"spline-surface-control-net-{scenario}"];
        double[] knots = [0, 0, 0, 0, 10, 10, 10, 10];
        var points = new Point3d[16];
        for (var u = 0; u < 4; u++)
            for (var v = 0; v < 4; v++)
            {
                var point = new Point3d(u * 10d / 3, v * 10d / 3, 0);
                points[4 * u + v] = scenario switch
                {
                    1 when u == 2 && v is 1 or 2 => point with { X = .5 },
                    2 when u == 1 => default,
                    3 when u == 2 => default,
                    _ => point,
                };
            }
        var surface = new BSplineSurface(3, 3, points, knots, knots);
        // The saved fixture predates 27c9b59. The first collapsed row in scenario 2 is
        // inside a single Bézier span, so test 3 no longer fails (the pinned native
        // a_collapsed_row_inside_a_span_is_not_degenerate test). No grid line reverses.
        var expected = scenario == 2
            ? SplineSurfaceControlNetIssues.None
            : (SplineSurfaceControlNetIssues)((int)native[0] + 2 * (int)native[1] + 4 * (int)native[2]);
        await Assert.That(surface.CheckControlNet()).IsEqualTo(expected);

        if (scenario < 2)
        {
            var sheet = BrepFaceLoopValidationTests.MakeFace(12);
            var body = new Brep(sheet.Vertices.ToArray(), sheet.Edges.ToArray(), sheet.Loops.ToArray(),
                [new(surface, [new(0)])], sheet.Shells.ToArray(), sheet.Regions.ToArray(), sheet.Tolerance);
            var check = body.CheckBrep();
            await Assert.That(check.GeometryChecked).IsEqualTo(native[3] != 0);
            await Assert.That(check.Findings.Any(finding => finding is
                { Kind: BrepValidationKind.SplineControlNet, Severity: BrepValidationSeverity.Failure, Index: 0 }))
                .IsEqualTo(native[4] != 0);
        }
    }

    /// <summary>Replays the pinned degenerate row witnesses independently of the earlier internal-pole test.</summary>
    [Test]
    [Arguments(0, true)]
    [Arguments(1, false)]
    [Arguments(2, false)]
    [Arguments(3, false)]
    [Arguments(4, true)]
    [Arguments(5, true)]
    [Arguments(6, false)]
    [Arguments(7, false)]
    [Arguments(8, true)]
    public async Task Should_require_a_collapsed_control_line_to_support_an_interior_iso_line(int scenario, bool expected)
    {
        // surface/surface/assert_valid.rs::degenerate_control_point_row_ignores_placement,
        // a_pole_fan_is_not_a_degenerate_row and a_collapsed_row_inside_a_span_is_not_degenerate.
        const double c = 1000;
        const double d = .9e-3;
        const double tolerance = 1e-3;
        var surface = scenario switch
        {
            0 => QuadraticRows(
            [
                [new(c - 10, c - 10, c), new(c - 10, c, c), new(c - 10, c + 10, c)],
                [new(c, c, c), new(c, c, c), new(c, c, c)],
                [new(c, c, c), new(c, c, c), new(c, c, c)],
                [new(c + 10, c - 10, c), new(c + 10, c, c), new(c + 10, c + 10, c)],
            ]),
            1 => QuadraticRows(
            [
                [new(-d, -d, 0), new(0, -d, 0), new(d, -d, 0)],
                [new(-d, 0, 0), default, new(d, 0, 0)],
                [new(-d, d, 0), new(0, d, 0), new(d, d, 0)],
            ]),
            2 => QuadraticRows([Ring(1, 1), Ring(0, 1), Ring(0, 0)]),
            3 => QuadraticRows([Ring(0, 0), Ring(0, 1), Ring(1, 1)]),
            4 => QuadraticRows([Ring(0, 0), Ring(0, 1), Ring(0, 2), Ring(1, 3)]),
            5 => QuadraticRows([Ring(1, 0), Ring(0, 1), Ring(0, 2), Ring(1, 3), Ring(1, 4)],
                [0, 0, 0, .5, .5, 1, 1, 1]),
            6 => QuadraticRows([Ring(20, 0), Ring(0, 20), Ring(20, 40)]),
            // A noncollapsed first interior row stops the native scan even if a later row collapses.
            7 => QuadraticRows([Ring(1, 0), Ring(1, 1), Ring(0, 2), Ring(1, 3), Ring(1, 4)],
                [0, 0, 0, .5, .5, 1, 1, 1]),
            // Degree one in U leaves no interior U line; then the V scan finds the collapsed V support.
            8 => new BSplineSurface(1, 2, [default, new(0, 0, 1), new(0, 0, 2), new(0, 0, 3),
                default, new(0, 0, 1), new(0, 0, 2), new(2, 0, 3)], [0, 0, 1, 1], [0, 0, 0, .5, 1, 1, 1]),
            _ => throw new ArgumentOutOfRangeException(nameof(scenario)),
        };
        var nativeTolerance = scenario is >= 2 and <= 8 ? 1e-6 : tolerance;
        await Assert.That(SplineSurfaceControlNetValidation.HasDegenerateControlLine(surface, nativeTolerance, default))
            .IsEqualTo(expected);

        if (scenario is 0 or 5)
            await Assert.That(surface.CheckControlNet()).IsEqualTo(SplineSurfaceControlNetIssues.InternalPole);
        if (scenario is 4 or 8)
            await Assert.That(surface.CheckControlNet()).IsEqualTo(SplineSurfaceControlNetIssues.DegenerateControlLine);
    }

    /// <summary>Measures the longest side of each supporting line's box, including the tolerance boundary.</summary>
    [Test]
    [Arguments(.125, .125, true)]
    [Arguments(.125, .126, false)]
    [Arguments(0d, 1e-5, true)]
    [Arguments(-1d, 1.1e-5, false)]
    public async Task Should_use_the_row_extent_and_default_zone_tolerance(double tolerance, double width, bool expected)
    {
        var surface = QuadraticRows(
        [
            Ring(1, 1000),
            [new(1000, 0, 1001), new(1000, width / 2, 1001), new(1000, width, 1001)],
            [new(1000, 0, 1002), new(1000, width / 2, 1002), new(1000, width, 1002)],
            Ring(1, 1003),
        ]);
        await Assert.That(SplineSurfaceControlNetValidation.HasDegenerateControlLine(surface, tolerance, default))
            .IsEqualTo(expected);
    }

    /// <summary>Uses the native unique-knot effective zero when identifying the supporting lines.</summary>
    [Test]
    [Arguments(5e-13, false)]
    [Arguments(2e-12, true)]
    public async Task Should_use_native_knot_run_tolerance_for_the_degeneration_test(double knot, bool expected)
    {
        // get_knots groups the first value with a knot within 10^-12. In that case
        // this surface has no distinct interior knot supporting the two collapsed lines.
        var surface = QuadraticRows([Ring(1, 0), Ring(0, 1), Ring(0, 2), Ring(1, 3)],
            [0, 0, 0, knot, 1, 1, 1]);
        await Assert.That(SplineSurfaceControlNetValidation.HasDegenerateControlLine(surface, 1e-6, default))
            .IsEqualTo(expected);
    }

    private static Point3d[] Ring(double radius, double height) =>
        [new(radius, 0, height), new(radius, radius, height), new(0, radius, height)];

    private static BSplineSurface QuadraticRows(Point3d[][] rows, double[]? knotsU = null)
    {
        var spans = rows.Length - 2;
        knotsU ??= [0, 0, 0, .. Enumerable.Range(1, spans - 1).Select(i => (double)i / spans), 1, 1, 1];
        return new(2, 2, rows.SelectMany(row => row).ToArray(), knotsU, [0, 0, 0, 1, 1, 1]);
    }

    /// <summary>Checks an exact collapsed span in a rational net and rejection of non-Cartesian data.</summary>
    [Test]
    public async Task Should_use_only_the_active_transverse_control_span()
    {
        double[] u = [0, 0, 0, .5, 1, 1, 1];
        double[] v = [0, 0, .5, 1, 1];
        var points = new Point3d[12];
        for (var i = 0; i < 4; i++)
            for (var j = 0; j < 3; j++)
                points[i * 3 + j] = i is 1 or 2 && j > 0 ? new(1, 1, 0) : new(i, j, 0);
        var surface = new BSplineSurface(2, 1, points, u, v, [.5, 1, 2, 1, 2, 1, 1, 2, 4, 1, 2, 1]);
        var pole = surface.FindInternalControlNetPole();
        await Assert.That(pole).IsEqualTo(new SplineSurfaceControlPole(SurfaceParameterAxis.U, .5, new(.5, 1), null));
        await Assert.That(surface.Evaluate(.5, .7)).IsEqualTo(new Point3d(1, 1, 0));

        var controls = Array.ConvertAll(points, point => HomogeneousPoint3d.FromCartesian(point));
        controls[5] = new(new(0, 1, 0), 0);
        var homogeneous = new HomogeneousBSplineSurface(2, 1, controls, u, v);
        await Assert.That(() => homogeneous.FindInternalControlNetPole()).Throws<ArithmeticException>();
        await Assert.That(() => surface.FindInternalControlNetPole(double.NaN)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => surface.CheckControlNet(new(true))).Throws<OperationCanceledException>();
    }
}
