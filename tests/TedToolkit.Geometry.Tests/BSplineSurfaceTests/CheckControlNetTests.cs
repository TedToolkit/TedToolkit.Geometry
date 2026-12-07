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
        var expected = (SplineSurfaceControlNetIssues)((int)native[0] + 2 * (int)native[1] + 4 * (int)native[2]);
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
