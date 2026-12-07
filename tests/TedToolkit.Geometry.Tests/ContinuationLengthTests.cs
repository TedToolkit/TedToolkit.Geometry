namespace TedToolkit.Geometry.Tests;

internal sealed class ContinuationLengthTests
{
    [Test]
    [Arguments("short-u")]
    [Arguments("short-v")]
    [Arguments("rational-u")]
    [Arguments("nonlinear-u")]
    public async Task Should_enclose_subspan_lengths_using_the_actual_parameter_speed(string name)
    {
        var reference = (await ReadNative())[name];
        await Assert.That(reference[0]).IsEqualTo(1);
        const double far = 1e9;
        var step = Math.ScaleB(1, -41);
        var alongV = name == "short-v";
        var nonlinear = name == "nonlinear-u";
        double[] weights = name switch
        {
            "rational-u" => [1, 2, 1, 2],
            "nonlinear-u" => [1, 1, 9, 9],
            _ => [],
        };
        var surface = new BSplineSurface(1, 1,
            [new(far, -far, far), new(far, -far + 4, far),
             new(far + 8, -far, far), new(far + 12, -far + 4, far)],
            [0, 0, 1, 1], [0, 0, 1, 1], weights);
        var box = alongV ? new Bounds2d(0, step, 1, 1) : new(0, 0, nonlinear ? .5 : 1 - step, 1);
        var side = alongV ? SurfaceBoundarySides.MinimumV : SurfaceBoundarySides.MaximumU;
        var actual = surface.GetLengthAcrossSide(side, box);
        var expected = name switch
        {
            "short-v" => step * Math.Sqrt(20),
            "rational-u" => step * (32d / 3),
            "nonlinear-u" => 1d,
            _ => step * 10,
        };
        await Assert.That(actual.Converged).IsTrue();
        await Assert.That(actual.Lower).IsLessThanOrEqualTo(expected);
        await Assert.That(actual.Upper).IsGreaterThanOrEqualTo(expected);
        await Assert.That(actual.Lower).IsLessThanOrEqualTo(reference[3]);
        await Assert.That(actual.Upper).IsGreaterThanOrEqualTo(reference[2]);
        await Assert.That(actual.Upper - actual.Lower).IsLessThan(expected * 2e-13);
        if (!nonlinear)
            await Assert.That(actual.Resolution).IsGreaterThan(actual.Upper);
    }

    [Test]
    [Arguments("arc-short", false)]
    [Arguments("arc-long", true)]
    [Arguments("arc-diameter", true)]
    [Arguments("arc-ambiguous", null)]
    public async Task Should_enclose_circular_lengths_on_each_admissible_branch(string name, bool? longArc)
    {
        var reference = (await ReadNative())[name];
        await Assert.That(reference[0]).IsEqualTo(1);
        var diameter = name == "arc-diameter";
        var chord = diameter ? new RoundedInterval(4 - 1e-10, 4 + 1e-10) : new(2 - 1e-8, 2 + 1e-8);
        var radiusError = diameter ? 1e-9 : 1e-8;
        var radius = new RoundedInterval(2 - radiusError, 2 + radiusError);
        await Assert.That(CertifiedCircularArcLength.TryEnclose(chord, radius, longArc, out var length)).IsTrue();
        await Assert.That(length.Low).IsLessThanOrEqualTo(reference[1]);
        await Assert.That(length.High).IsGreaterThanOrEqualTo(reference[1]);
        await Assert.That(length.Low).IsGreaterThanOrEqualTo(reference[2]);
        await Assert.That(length.High).IsLessThanOrEqualTo(reference[3]);

        if (longArc is null)
        {
            await Assert.That(length.Low).IsLessThan(2 * (Math.PI / 3));
            await Assert.That(length.High).IsGreaterThan(10 * (Math.PI / 3));
        }
        if (diameter)
        {
            var r = radius.High;
            var perturbed = 2 * r * (Math.PI - Math.Asin(chord.Low / (2 * r)));
            await Assert.That(length.High).IsGreaterThanOrEqualTo(perturbed);
            await Assert.That(length.High - length.Low).IsGreaterThan(1e-5);
        }
    }

    [Test]
    public async Task Should_refuse_to_certify_a_radius_enclosure_that_reaches_zero()
    {
        var reference = (await ReadNative())["arc-radius-unresolved"];
        await Assert.That(CertifiedCircularArcLength.TryEnclose(new(2 - 1e-8, 2 + 1e-8), new(0, 4), false, out _))
            .IsEqualTo(reference[0] != 0);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("continuation_length", "TEDTOOLKIT_CONTINUATION_LENGTH_SOLIDCORE_REFERENCE");
}
