using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceGridFittingParityTests
{
    private static readonly double[] U = [-2, -1.1, .5, 1.55, 3];
    private static readonly double[] V = [-1, -.18, .89, 2];
    private static readonly double[] KnotsU = [-2, -2, -2, -2, .72, 3, 3, 3, 3];
    private static readonly double[] KnotsV = [-1, -1, -1, .42, 2, 2, 2];

    [Test]
    [Arguments("uniform", SplineInterpolationParameterization.Uniform)]
    [Arguments("chord", SplineInterpolationParameterization.ChordLength)]
    [Arguments("centripetal", SplineInterpolationParameterization.Centripetal)]
    public async Task Should_match_common_and_directional_sample_parameters(string key, SplineInterpolationParameterization mode)
    {
        var points = Grid(5, 4);
        var native = (await LoftCircleMatchingTests.ReadNative())[$"surface-fit-{key}-sites"];
        var (u, v) = BSplineSurface.GetGridInterpolationParameters(points, 5, 4, mode);
        await CheckScalars(u, native, 0);
        await CheckScalars(v, native, u.Length);
        await CheckScalars(BSplineSurface.GetGridInterpolationParameters(points, 5, 4, SurfaceParameterAxis.U, mode), native, 0);
        await CheckScalars(BSplineSurface.GetGridInterpolationParameters(points, 5, 4, SurfaceParameterAxis.V, mode), native, u.Length);
    }

    [Test]
    public async Task Should_match_collapsed_direction_and_single_row_sample_parameters()
    {
        var proofs = await LoftCircleMatchingTests.ReadNative();
        var collapsed = Enumerable.Repeat(new Point3d(1, 1, 1), 12).ToArray();
        var sites = BSplineSurface.GetGridInterpolationParameters(collapsed, 4, 3, SurfaceParameterAxis.U,
            SplineInterpolationParameterization.Centripetal);
        await CheckScalars(sites, proofs["surface-fit-collapsed-axis"], 0);
        await Assert.That(() => BSplineSurface.GetGridInterpolationParameters(collapsed, 4, 3)).Throws<ArithmeticException>();
        var single = BSplineSurface.GetGridInterpolationParameters([default, new(1, 0, 0), new(3, 0, 0)], 1, 3,
            SurfaceParameterAxis.U);
        await CheckScalars(single, proofs["surface-fit-single-axis"], 0);
    }

    [Test]
    public async Task Should_match_cartesian_and_homogeneous_controls_on_prescribed_knots()
    {
        var points = Grid(5, 4);
        var native = await LoftCircleMatchingTests.ReadNative();
        var cartesian = BSplineSurface.InterpolateGrid(points, U, V, 3, 2, KnotsU, KnotsV);
        await CheckSurface(cartesian, native["surface-fit-explicit-net"]);

        var samples = HomogeneousSamples(points);
        var homogeneous = HomogeneousBSplineSurface.InterpolateGrid(samples, U, V, 3, 2, KnotsU, KnotsV);
        await CheckHomogeneousSurface(homogeneous, native["surface-fit-homogeneous-net"]);
        for (var i = 0; i < U.Length; i++)
            for (var j = 0; j < V.Length; j++)
            {
                var index = i * V.Length + j;
                await Assert.That(cartesian.Evaluate(U[i], V[j]).OffsetFrom(points[index]).Length).IsLessThan(1e-10);
                var lifted = homogeneous.EvaluateHomogeneous(U[i], V[j]);
                await Assert.That(lifted.Numerator.Subtract(samples[index].Numerator).Length).IsLessThan(1e-10);
                await Assert.That(lifted.Weight).IsEqualTo(samples[index].Weight).Within(1e-11);
            }
    }

    [Test]
    [Arguments("chord", SplineInterpolationParameterization.ChordLength)]
    [Arguments("centripetal", SplineInterpolationParameterization.Centripetal)]
    public async Task Should_match_parameters_of_signed_and_zero_weight_samples(string key, SplineInterpolationParameterization spacing)
    {
        var samples = HomogeneousSamples(Grid(5, 4));
        var native = await LoftCircleMatchingTests.ReadNative();
        var expected = native[$"surface-fit-homogeneous-{key}-sites"];
        var (u, v) = HomogeneousBSplineSurface.GetGridInterpolationParameters(samples, 5, 4, spacing);
        await CheckScalars(u, expected, 0);
        await CheckScalars(v, expected, u.Length);
        await CheckScalars(HomogeneousBSplineSurface.GetGridInterpolationParameters(samples, 5, 4, SurfaceParameterAxis.U, spacing), expected, 0);
        await CheckScalars(HomogeneousBSplineSurface.GetGridInterpolationParameters(samples, 5, 4, SurfaceParameterAxis.V, spacing), expected, u.Length);

        var surface = HomogeneousBSplineSurface.InterpolateGrid(samples, 5, 4, 3, 2, spacing);
        if (spacing == SplineInterpolationParameterization.ChordLength)
            await CheckHomogeneousSurface(surface, native["surface-fit-homogeneous-automatic"]);
        for (var i = 0; i < u.Length; i++)
            for (var j = 0; j < v.Length; j++)
            {
                var actual = surface.EvaluateHomogeneous(u[i], v[j]);
                var sample = samples[i * v.Length + j];
                await Assert.That(actual.Numerator.Subtract(sample.Numerator).Length).IsLessThan(1e-10);
                await Assert.That(actual.Weight).IsEqualTo(sample.Weight).Within(1e-11);
            }
    }

    [Test]
    public async Task Should_use_weight_differences_when_numerator_coordinates_are_identical()
    {
        var samples = new[] { -2d, 0, 4 }.SelectMany(weight =>
            new[] { new HomogeneousPoint3d(default, weight), new HomogeneousPoint3d(default, weight + .5) }).ToArray();
        var native = (await LoftCircleMatchingTests.ReadNative())["surface-fit-weight-only-axis"];
        await CheckScalars(HomogeneousBSplineSurface.GetGridInterpolationParameters(samples, 3, 2, SurfaceParameterAxis.U), native, 0);
        var large = samples.Select(sample => sample with { Weight = Math.ScaleB(sample.Weight, 900) }).ToArray();
        await CheckScalars(HomogeneousBSplineSurface.GetGridInterpolationParameters(large, 3, 2, SurfaceParameterAxis.U), native, 0);
        var collapsed = new HomogeneousPoint3d[9];
        var sites = HomogeneousBSplineSurface.GetGridInterpolationParameters(collapsed, 3, 3, SurfaceParameterAxis.V);
        await Assert.That(sites.SequenceEqual(new double[] { 0, 0, 1 })).IsTrue();
        await Assert.That(() => HomogeneousBSplineSurface.GetGridInterpolationParameters(collapsed, 3, 3)).Throws<ArithmeticException>();
    }

    [Test]
    public async Task Should_match_ordered_point_and_control_net_factories_through_portable_records()
    {
        var grid = Grid(5, 7);
        var native = await LoftCircleMatchingTests.ReadNative();
        var bicubic = SurfaceOperations.ApproximateOrderedPoints(grid, 5, 7);
        await CheckSurface((BSplineSurface)SurfaceConverter.ToKernel(bicubic), native["surface-fit-ordered-bicubic"]);
        var custom = BSplineSurface.ApproximateOrderedPoints(grid, 5, 7, 2, 4);
        await CheckSurface(custom, native["surface-fit-ordered-custom"]);
        await Assert.That(custom.ControlPointCountU).IsEqualTo(5);
        await Assert.That(custom.ControlPointCountV).IsEqualTo(7);
        var controls = SurfaceOperations.CreateCubicFromControlPoints(grid, 5, 7);
        await CheckSurface((BSplineSurface)SurfaceConverter.ToKernel(controls), native["surface-fit-bicubic-controls"]);
        var corners = SurfaceOperations.CreateBilinear(default, new(1, 0, 0), new(0, 1, 0), new(1, 1, 2));
        await CheckSurface((BSplineSurface)SurfaceConverter.ToKernel(corners), native["surface-fit-bilinear-controls"]);
        await Assert.That(native["surface-fit-ordered-refusals"].All(value => value == 1)).IsTrue();
        await Assert.That(() => SurfaceOperations.ApproximateOrderedPoints(grid[..34], 5, 7)).Throws<ArgumentException>();
        await Assert.That(() => SurfaceOperations.ApproximateOrderedPoints(grid[..21], 3, 7)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BSplineSurface.ApproximateOrderedPoints([], 0, 4)).Throws<ArgumentException>();
        await Assert.That(() => SurfaceOperations.CreateCubicFromControlPoints(grid[..34], 5, 7)).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_honor_linear_samples_that_do_not_coincide_with_the_prescribed_knots()
    {
        Point3d[] samples = [new(0, 0, 0), new(0, 1, 1), new(2, 0, 1), new(2, 1, 2), new(3, 0, 1.5), new(3, 1, 2.5)];
        var surface = BSplineSurface.InterpolateGrid(samples, [0, .4, 1], [0, 1], 1, 1,
            [0, 0, .6, 1, 1], [0, 0, 1, 1]);
        await Assert.That(surface.Evaluate(.4, 0).OffsetFrom(samples[2]).Length).IsLessThan(1e-12);
        await Assert.That(surface.Evaluate(.4, 1).OffsetFrom(samples[3]).Length).IsLessThan(1e-12);
        await Assert.That(surface.KnotsU[2]).IsEqualTo(.6);
    }

    [Test]
    public async Task Should_match_scalar_coefficients_and_values_on_nonunit_parameters()
    {
        var values = new double[U.Length * V.Length];
        for (var i = 0; i < U.Length; i++)
            for (var j = 0; j < V.Length; j++)
                values[i * V.Length + j] = .7 * i * i - .4 * j * j + .2 * i * j;
        var function = BSplineSurfaceFunction.InterpolateGrid(values, U, V, 3, 2);
        var large = BSplineSurfaceFunction.InterpolateGrid(values.Select(x => Math.ScaleB(x, 900)).ToArray(), U, V, 3, 2);
        var native = await LoftCircleMatchingTests.ReadNative();
        var expected = native["surface-fit-scalar-net"];
        await CheckScalars(function.KnotsU.ToArray(), expected, 0);
        await CheckScalars(function.KnotsV.ToArray(), expected, function.KnotsU.Length);
        await CheckScalars(function.Coefficients.ToArray(), expected, function.KnotsU.Length + function.KnotsV.Length);
        for (var i = 0; i < U.Length; i++)
            for (var j = 0; j < V.Length; j++)
                await Assert.That(function.Evaluate(U[i], V[j])).IsEqualTo(values[i * V.Length + j]).Within(1e-10);
        var sampleSites = new (double U, double V)[] { (-2, -1), (-.4, .2), (.61, 1.4), (3, 2) };
        for (var i = 0; i < sampleSites.Length; i++)
        {
            var (u, v) = sampleSites[i];
            await Assert.That(function.Evaluate(u, v)).IsEqualTo(native["surface-fit-scalar-eval"][i]).Within(1e-10);
            await Assert.That(Math.ScaleB(large.Evaluate(u, v), -900)).IsEqualTo(function.Evaluate(u, v)).Within(1e-12);
        }
    }

    [Test]
    public async Task Should_match_rectangular_least_squares_for_plane_freeform_and_ruled_grids()
    {
        var native = await LoftCircleMatchingTests.ReadNative();
        var plane = Enumerable.Range(0, 9).SelectMany(i => Enumerable.Range(0, 7)
            .Select(j => new Point3d(i, 2 * j, .5 * i - j))).ToArray();
        var fit = BSplineSurface.ApproximateGrid(plane, 9, 7, 6, 5, 3, 2);
        await CheckSurface(fit, native["surface-fit-plane"]);
        for (var i = 0; i < 9; i++)
            for (var j = 0; j < 7; j++)
                await Assert.That(fit.Evaluate(i / 8d, j / 6d).OffsetFrom(plane[i * 7 + j]).Length).IsLessThan(1e-10);
        await CheckSurface(BSplineSurface.ApproximateGrid(Grid(8, 6), 8, 6, 5, 4, 3, 2,
            SplineInterpolationParameterization.Uniform), native["surface-fit-freeform"]);
        await CheckSurface(BSplineSurface.ApproximateGrid(plane, 9, 7, 2, 4, 1, 2,
            SplineInterpolationParameterization.Uniform), native["surface-fit-ruled"]);
    }

    [Test]
    public async Task Should_match_invalid_grid_basis_and_degree_refusals()
    {
        var native = (await LoftCircleMatchingTests.ReadNative())["surface-fit-refusals"];
        await Assert.That(native.All(value => value == 1)).IsTrue();
        await Assert.That(() => BSplineSurface.InterpolateGrid(Grid(5, 4), U, V, 3, 2, KnotsV, KnotsV)).Throws<ArgumentException>();
        await Assert.That(() => BSplineSurfaceFunction.InterpolateGrid(new double[20], U, V, 5, 2)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BSplineSurface.ApproximateGrid(new Point3d[63], 9, 7, 10, 4, 2, 2)).Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Rejects a valid sample grid whose least-squares basis workspace exceeds the native limit.</summary>
    [Test]
    public async Task Should_refuse_grid_approximation_when_the_basis_workspace_exceeds_the_native_limit()
    {
        const int countU = 65_539;
        const int degreeU = 2_047;
        var points = new Point3d[2 * countU];
        for (var i = 0; i < countU; i++)
        {
            points[2 * i] = new(i, 0, 0);
            points[2 * i + 1] = new(i, 1, 0);
        }

        // The native block holds 65,537 rows of 2,048 doubles, one row over 1 GiB.
        var error = await Assert.That(() => BSplineSurface.ApproximateGrid(points, countU, 2, degreeU + 1, 2, degreeU, 1,
            SplineInterpolationParameterization.Uniform)).Throws<ArgumentException>();
        await Assert.That(error?.ParamName).IsEqualTo("points");

        var invalid = await Assert.That(() => BSplineSurface.ApproximateGrid(points, countU, 2, degreeU + 1, 2, degreeU, 1,
            (SplineInterpolationParameterization)(-1))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(invalid?.ParamName).IsEqualTo("parameterization");
    }

    private static Point3d[] Grid(int rows, int columns) => Enumerable.Range(0, rows)
        .SelectMany(i => Enumerable.Range(0, columns).Select(j =>
            new Point3d(i + .1 * j, j + .04 * i, .1 * i * i - .08 * j * j + .04 * i * j + .03 * Math.Sin(i + j))))
        .ToArray();

    private static HomogeneousPoint3d[] HomogeneousSamples(Point3d[] points) => points.Select((point, index) =>
    {
        var (i, j) = Math.DivRem(index, 4);
        var weight = i == 2 && j == 1 ? 0 : 1 - .65 * i + .3 * j;
        return new HomogeneousPoint3d(new(point.X, point.Y, point.Z), weight);
    }).ToArray();

    private static async Task CheckHomogeneousSurface(HomogeneousBSplineSurface surface, double[] expected)
    {
        await CheckScalars(surface.KnotsU.ToArray(), expected, 0);
        await CheckScalars(surface.KnotsV.ToArray(), expected, surface.KnotsU.Length);
        var offset = surface.KnotsU.Length + surface.KnotsV.Length;
        for (var i = 0; i < surface.ControlPoints.Length; i++)
        {
            var control = surface.ControlPoints[i];
            await Assert.That(control.Numerator.Subtract(AdvancedSplineGeometryParityTests.ReadVector(expected, offset + 4 * i)).Length)
                .IsLessThan(1e-10);
            await Assert.That(control.Weight).IsEqualTo(expected[offset + 4 * i + 3]).Within(1e-11);
        }
    }

    private static async Task CheckSurface(BSplineSurface surface, double[] expected)
    {
        var ku = surface.KnotsU.ToArray();
        var kv = surface.KnotsV.ToArray();
        await CheckScalars(ku, expected, 0);
        await CheckScalars(kv, expected, ku.Length);
        var points = surface.ControlPoints.ToArray();
        var offset = ku.Length + kv.Length;
        await Assert.That(points.Length * 3 + offset).IsEqualTo(expected.Length);
        for (var i = 0; i < points.Length; i++)
            await Assert.That(points[i].OffsetFrom(AdvancedSplineGeometryParityTests.ReadPoint(expected, offset + 3 * i)).Length)
                .IsLessThan(1e-9);
    }

    private static async Task CheckScalars(double[] actual, double[] expected, int offset)
    {
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[offset + i]).Within(1e-10);
    }
}
