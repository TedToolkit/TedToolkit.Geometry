namespace TedToolkit.Geometry.Tests;

internal sealed class SampledCurveDeviationTests
{
    /// <summary>Compares every measured station and the availability of a whole-curve certificate.</summary>
    [Test]
    [Arguments("parallel", 11)]
    [Arguments("offset-cubic", 9)]
    [Arguments("rational", 9)]
    public async Task Should_compare_curve_stations_and_the_optional_bound(string scenario, int count)
    {
        BSplineCurve first;
        BSplineCurve second;
        if (scenario == "parallel")
        {
            first = new(1, [default, new(10, 0, 0)], [0, 0, 1, 1], [2, 2]);
            second = new(1, [new(0, 5, 0), new(10, 5, 0)], [0, 0, 1, 1]);
        }
        else
        {
            Point3d[] controls = [default, new(3, 4, 0), new(7, -2, 0), new(10, 1, 0)];
            double[] weights = scenario == "rational" ? [1, 1.5, .8, 1] : [];
            first = new(3, controls, [0, 0, 0, 0, 1, 1, 1, 1], weights);
            second = new(3, Array.ConvertAll(controls, p => p with { Z = .0056 }), [0, 0, 0, 0, 1, 1, 1, 1], weights);
        }
        var result = SampledCurveDeviations.MeasureToCurve(first, second, count);
        var native = (await CurvatureSampleReference.Read())[$"curve-deviation-{scenario}"];
        await Compare(result!, native, count, 8e-6);
        await Assert.That(result!.Samples[0].SourceParameter).IsEqualTo(0d);
        await Assert.That(result.Samples[^1].SourceParameter).IsEqualTo(1d);
        if (native[1] >= 0)
        {
            await Assert.That(result.CertifiedUpperBound!.Value).IsEqualTo(native[1]).Within(2e-10);
            await Assert.That(result.CertifiedUpperBound.Value).IsGreaterThanOrEqualTo(result.WorstSample.Distance);
        }
        else
        {
            await Assert.That(result.CertifiedUpperBound).IsNull();
        }
    }

    /// <summary>Verifies projected station pairs on a cropped plane, its spline form, and a cylinder.</summary>
    [Test]
    [Arguments("plane", 6)]
    [Arguments("spline", 6)]
    [Arguments("cylinder", 5)]
    public async Task Should_measure_deviation_to_the_requested_surface_rectangle(string scenario, int count)
    {
        var cylinder = scenario == "cylinder";
        var curve = cylinder ? new LineSegment3d(new(3, 1, .5), new(4, 2, 2)) :
            new LineSegment3d(new(.5, .75, .25), new(3, 1.25, 1.5));
        var domain = cylinder ? new Bounds2d(0, 0, Math.PI / 2, 3) : new(0, 0, 2, 2);
        ISurface3d surface = scenario switch
        {
            "cylinder" => new CylinderSurface3d(Frame3d.Identity, 2),
            "spline" => new BSplineSurface(1, 1, [default, new(0, 2, 0), new(2, 0, 0), new(2, 2, 0)], [0, 0, 2, 2], [0, 0, 2, 2]),
            _ => new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)),
        };
        var nativeCase = cylinder ? "cylinder" : "plane";
        var native = (await CurvatureSampleReference.Read())[$"curve-deviation-{nativeCase}"];
        var result = SampledCurveDeviations.MeasureToSurface(curve, surface, domain, count);
        await Compare(result!, native, count, 1e-5);
        await Assert.That(result!.CertifiedUpperBound).IsNull();
        if (!cylinder)
            await Assert.That(result.WorstSample.TargetPoint.X).IsEqualTo(2d).Within(2e-12);
    }

    /// <summary>Checks the worst offset error and its two witness positions.</summary>
    [Test]
    public async Task Should_find_the_worst_error_from_a_requested_offset()
    {
        var reference = new LineSegment3d(default, new(10, 0, 0));
        var leaning = new LineSegment3d(new(0, 5, 0), new(10, 4, 0));
        var native = (await CurvatureSampleReference.Read())["curve-deviation-offset-error"];
        var result = SampledCurveDeviations.MeasureOffsetError(leaning, reference, 5, 11)!.Value;
        await Assert.That(result.Error).IsEqualTo(native[0]).Within(2e-12);
        await VolumeCompositionFixture.Compare(result.WorstSample.SourcePoint, native, 1);
        await VolumeCompositionFixture.Compare(result.WorstSample.TargetPoint, native, 4);
        await Assert.That(result.WorstSample.SourceParameter).IsEqualTo(1d);
    }

    /// <summary>Checks invalid station counts and a negative distance.</summary>
    [Test]
    public async Task Should_reject_invalid_sampling_arguments()
    {
        var native = (await CurvatureSampleReference.Read())["curve-deviation-invalid"];
        await Assert.That(native.All(value => value == 1)).IsTrue();
        var segment = new LineSegment3d(default, new(1, 0, 0));
        await Assert.That(() => SampledCurveDeviations.MeasureToCurve(segment, segment, 1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SampledCurveDeviations.MeasureToCurve(segment, segment, 10001)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SampledCurveDeviations.MeasureOffsetError(segment, segment, -1, 4)).Throws<ArgumentOutOfRangeException>();
    }

    private static async Task Compare(SampledCurveDeviation result, double[] native, int count, double tolerance)
    {
        await Assert.That(result.Samples.Length).IsEqualTo(count);
        await Assert.That(result.Samples.Length).IsEqualTo((native.Length - 8) / 6);
        await Assert.That(result.WorstSample.Distance).IsEqualTo(native[0]).Within(tolerance);
        for (var i = 0; i < result.Samples.Length; i++)
        {
            var sample = result.Samples[i];
            var at = 8 + 6 * i;
            await Assert.That(sample.SourcePoint.OffsetFrom(new(native[at], native[at + 1], native[at + 2])).Length).IsLessThan(tolerance);
            await Assert.That(sample.TargetPoint.OffsetFrom(new(native[at + 3], native[at + 4], native[at + 5])).Length).IsLessThan(tolerance);
        }
    }
}
