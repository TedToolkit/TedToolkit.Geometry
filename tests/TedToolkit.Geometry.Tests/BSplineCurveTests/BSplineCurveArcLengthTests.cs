namespace TedToolkit.Geometry.Tests;

internal sealed class BSplineCurveArcLengthTests
{
    /// <summary>Replays fixed Rust curve length measurements over complete and clipped spans.</summary>
    [Test]
    public async Task Should_integrate_the_span_speed_over_the_authored_interval()
    {
        var expected = await ReadReference();
        var parabola = CreateParabola();
        var exact = 2 + Math.Sqrt(2) * Math.Asinh(1);
        var length = parabola.GetArcLength(relativeTolerance: 1e-10);
        await Assert.That(length).IsEqualTo(expected["arc-polynomial"][1]).Within(3e-11);
        await Assert.That(length).IsEqualTo(exact).Within(3e-11);
        var shortInterval = new ParameterInterval(.25, .25 + .5e-12);
        await Assert.That(parabola.GetArcLength(shortInterval, 1e-10)).IsEqualTo(expected["arc-short"][1]).Within(5e-16);

        var rational = new BSplineCurve(2, [new(0, 0, 0), new(1, 2, 0), new(2, 2, 0), new(3, 1, 1), new(4, 0, 1)],
            [0, 0, 0, .4, .4, 1, 1, 1], [1, .75, 1.5, 1, 2]);
        var complete = rational.GetArcLength(new(.125, .875), 1e-9);
        var left = rational.GetArcLength(new(.125, .4), 1e-9);
        var right = rational.GetArcLength(new(.4, .875), 1e-9);
        await Assert.That(complete).IsEqualTo(expected["arc-multispan"][1]).Within(1e-9);
        await Assert.That(left).IsEqualTo(expected["arc-multispan-left"][1]).Within(5e-10);
        await Assert.That(right).IsEqualTo(expected["arc-multispan-right"][1]).Within(5e-10);
        await Assert.That(complete).IsEqualTo(left + right).Within(1e-14);
    }

    /// <summary>Checks SolidCore's refusal when rounded derivative samples cannot resolve the requested accuracy.</summary>
    [Test]
    public async Task Should_refuse_an_unresolvable_accuracy()
    {
        var expected = await ReadReference();
        var parabola = CreateParabola();
        await Assert.That(expected["arc-unresolved"][0]).IsEqualTo(0);
        await Assert.That(() => parabola.GetArcLength(relativeTolerance: 1e-18)).Throws<ArithmeticException>();
    }

    /// <summary>Checks translated, reparameterized, and positionally broken curves.</summary>
    [Test]
    public async Task Should_measure_without_origin_scale_or_position_jumps()
    {
        var parabola = CreateParabola();
        var length = parabola.GetArcLength(relativeTolerance: 1e-10);
        var shift = Math.ScaleB(1, 40);
        var shifted = new BSplineCurve(2, [new(shift, -shift, 0), new(shift + 2, -shift, 0), new(shift + 2, 2 - shift, 0)],
            parabola.Knots);
        await Assert.That(shifted.GetArcLength(relativeTolerance: 1e-10)).IsEqualTo(length);

        var width = Math.ScaleB(1, -300);
        var scale = Math.ScaleB(1, -450);
        var reduced = new BSplineCurve(2, [new(0, 0, 0), new(2 * scale, 0, 0), new(2 * scale, 2 * scale, 0)],
            [0, 0, 0, width, width, width]);
        await Assert.That(reduced.GetArcLength(relativeTolerance: 1e-10) / scale).IsEqualTo(length).Within(1e-12);

        var broken = BSplineCurve.FromControlNet(2,
            [new(0, 0, 0), new(.5, 0, 0), new(1, 0, 0), new(10, 0, 0), new(10, 1, 0), new(10, 2, 0)],
            [0, 0, 0, .5, .5, .5, 1, 1, 1]);
        await Assert.That(broken.GetArcLength()).IsEqualTo(3).Within(1e-14);
        var travel = parabola.FindParameterAtArcLength(.125, parabola.GetArcLength(new(.125, .75), 1e-10), 1e-9);
        await Assert.That(travel.Parameter).IsEqualTo(.75).Within(1e-9);
        await Assert.That(travel.PastEnd).IsFalse();
    }

    /// <summary>Checks the exact displacement on a clipped degree-one rational span.</summary>
    [Test]
    public async Task Should_measure_a_short_rational_line_without_subtracting_rounded_points()
    {
        var expected = await ReadReference();
        var line = new BSplineCurve(1, [new(0, 0, 0), new(5, 0, 0)], [0, 0, 1, 1], [1, 2]);
        await Assert.That(line.GetArcLength(new(.125, .75))).IsEqualTo(expected["arc-linear-rational"][1]).Within(1e-13);

        var shift = Math.ScaleB(1, 40);
        var translated = new BSplineCurve(1, [new(shift, 0, 0), new(shift + 5, 0, 0)], line.Knots, line.Weights);
        var last = Math.BitDecrement(1);
        var length = translated.GetArcLength(new(last, 1));
        await Assert.That(length).IsEqualTo(10 * (1 - last) / (2 * (1 + last))).Within(1e-30);
    }

    private static BSplineCurve CreateParabola() =>
        new(2, [new(0, 0, 0), new(2, 0, 0), new(2, 2, 0)], [0, 0, 0, 1, 1, 1]);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("span_speed", "TEDTOOLKIT_SPAN_SPEED_REFERENCE");
}
