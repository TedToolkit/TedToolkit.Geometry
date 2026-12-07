namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceApproximationTests
{
    private static readonly Bounds2d UnitSquare = new(0, 0, 1, 1);

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_construct_the_native_bicubic_from_corner_data(bool firstOrderOnly)
    {
        var reference = (await ReadReference())["bilinear-controls"];
        ISurface3d source = Bilinear();
        if (firstOrderOnly)
            source = new FirstOrderSurface(source);
        var patch = source.CreateBicubicApproximation(UnitSquare);
        await Assert.That(patch.ActiveSurfaceBounds).IsEqualTo(UnitSquare);
        await Assert.That(patch.DegreeU).IsEqualTo(3);
        await Assert.That(patch.DegreeV).IsEqualTo(3);
        for (var u = 0; u < 4; u++)
            for (var v = 0; v < 4; v++)
                await CheckPoint(patch.ControlPoints[u * 4 + v], ReadPoint(reference, 3 * (v * 4 + u)), 1e-10);
    }

    [Test]
    public async Task Should_reuse_the_original_spline_or_approximate_it_at_the_original_parameters()
    {
        var reference = await ReadReference();
        var source = Bilinear();
        var copied = source.TryApproximateAsSpline(UnitSquare, 1e-6, out var reused, out var exactDeviation);
        await Assert.That(copied).IsEqualTo(reference["exact-copy"][0] == 1);
        await Assert.That(ReferenceEquals(source, reused)).IsTrue();
        await Assert.That(exactDeviation).IsEqualTo(reference["exact-copy"][1]);

        var fitted = source.TryApproximateAsSpline(UnitSquare, 1e-6, out var approximation, out var deviation, reuseExactSpline: false);
        await Assert.That(fitted).IsEqualTo(reference["bilinear"][0] == 1);
        await Assert.That(deviation).IsLessThanOrEqualTo(1e-12);
        await CheckReferenceSites(approximation!, UnitSquare, reference["bilinear"], 1e-12);

        var window = new Bounds2d(.1, .2, .8, .7);
        await Assert.That(source.TryApproximateAsSpline(window, 1e-6, out var extracted, out var extractDeviation)).IsTrue();
        await Assert.That(extracted!.ActiveSurfaceBounds).IsEqualTo(window);
        await Assert.That(extractDeviation).IsEqualTo(0);
        await CheckPoint(extracted.Evaluate(.77, .34), source.Evaluate(.77, .34), 1e-12);
    }

    [Test]
    [Arguments("wave")]
    [Arguments("quarter")]
    public async Task Should_refine_curved_offsets_and_check_every_patch(string key)
    {
        var reference = (await ReadReference())[key];
        var basis = key == "wave" ? Wave() : Quarter();
        var source = new OffsetSurface3d(basis, key == "wave" ? .5 : 2);
        var domain = basis.ActiveSurfaceBounds;
        const double tolerance = 1e-3;
        var success = source.TryApproximateAsSpline(domain, tolerance, out var fit, out var deviation);
        await Assert.That(success).IsEqualTo(reference[0] == 1);
        await Assert.That(fit!.ActiveSurfaceBounds).IsEqualTo(domain);
        await Assert.That(fit.Weights.IsEmpty).IsTrue();
        await Assert.That(deviation).IsLessThanOrEqualTo(tolerance);
        await Assert.That(fit.ControlPointCountU).IsGreaterThan(4);
        await CheckReferenceSites(fit, domain, reference, 2 * tolerance);

        var worst = 0d;
        for (var i = 0; i <= 120; i++)
            for (var j = 0; j <= 5; j++)
            {
                var (u, v) = (domain.U.Evaluate(i / 120d), domain.V.Evaluate(j / 5d));
                worst = Math.Max(worst, fit.Evaluate(u, v).OffsetFrom(source.Evaluate(u, v)).Length);
            }
        await Assert.That(worst).IsLessThanOrEqualTo(1.5 * tolerance);
    }

    [Test]
    public async Task Should_return_the_sampled_deviation_when_the_subdivision_budget_is_exhausted()
    {
        var reference = (await ReadReference())["wave-refused"];
        var wave = Wave();
        var source = new OffsetSurface3d(wave, .5);
        var success = source.TryApproximateAsSpline(wave.ActiveSurfaceBounds, 1e-3, out var fit, out var deviation,
            subdivisionLevel: 0);
        await Assert.That(success).IsEqualTo(reference[0] == 1);
        await Assert.That(fit).IsNull();
        await Assert.That(deviation).IsGreaterThanOrEqualTo(reference[1] - 1e-12);
        await Assert.That(deviation).IsGreaterThan(1e-3);
    }

    [Test]
    public async Task Should_reject_invalid_input_and_cancel_before_evaluating()
    {
        var source = Bilinear();
        await Assert.That(() => source.CreateBicubicApproximation(new Bounds2d(0, 0, 0, 1))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => source.TryApproximateAsSpline(UnitSquare, double.NaN, out _, out _)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => source.TryApproximateAsSpline(UnitSquare, 1e-3, out _, out _, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    private static BSplineSurface Bilinear() => new(1, 1,
        [new(0, 0, 0), new(0, 1, .2), new(1, 0, .1), new(1, 1, 0)], [0, 0, 1, 1], [0, 0, 1, 1]);

    private static BSplineSurface Wave() => new(3, 1,
        [new(0, 0, 0), new(0, 10, 0), new(2, 0, .4), new(2, 10, .4), new(4, 0, -.4), new(4, 10, -.4),
            new(6, 0, .4), new(6, 10, .4), new(8, 0, -.4), new(8, 10, -.4), new(10, 0, 0), new(10, 10, 0)],
        [0, 0, 0, 0, 1d / 3, 2d / 3, 1, 1, 1, 1], [0, 0, 10, 10]);

    private static BSplineSurface Quarter() => new(2, 1,
        [new(5, 0, 0), new(5, 0, 10), new(5, 5, 0), new(5, 5, 10), new(0, 5, 0), new(0, 5, 10)],
        [0, 0, 0, 1, 1, 1], [0, 0, 10, 10], [1, 1, Math.Sqrt(.5), Math.Sqrt(.5), 1, 1]);

    private static async Task CheckReferenceSites(BSplineSurface fit, Bounds2d domain, double[] reference, double tolerance)
    {
        (double U, double V)[] sites = [(0, 0), (.1, .2), (.5, .5), (.83, .9), (1, 1)];
        for (var i = 0; i < sites.Length; i++)
            await CheckPoint(fit.Evaluate(domain.U.Evaluate(sites[i].U), domain.V.Evaluate(sites[i].V)),
                ReadPoint(reference, 2 + 3 * i), tolerance);
    }

    private static async Task CheckPoint(Point3d point, Point3d expected, double tolerance) =>
        await Assert.That(point.OffsetFrom(expected).Length).IsLessThanOrEqualTo(tolerance);

    private static Point3d ReadPoint(double[] coordinates, int i) => new(coordinates[i], coordinates[i + 1], coordinates[i + 2]);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("surface_approximation", "TEDTOOLKIT_SURFACE_APPROXIMATION_REFERENCE");

    private sealed class FirstOrderSurface(ISurface3d source) : ISurface3d
    {
        public Point3d Evaluate(double u, double v) => source.Evaluate(u, v);
        public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v) =>
            source.EvaluateWithDerivatives(u, v);
    }
}
