namespace TedToolkit.Geometry.Tests;

internal sealed class OffsetCurveKnotTests
{
    /// <summary>Checks repeated source knots after trimming, reflection, and an inclusive knot filter.</summary>
    [Test]
    public async Task Should_retain_authored_knot_multiplicities_in_offset_parameter_order()
    {
        var reference = await ReadReference();
        var spline = new BSplineCurve(2, [new(0, 0, 0), new(1, 0, 0), new(2, 0, 0), new(3, 0, 0), new(4, 0, 0), new(5, 0, 0)],
            [0, 0, 0, .25, .5, .5, 1, 1, 1]);
        var offset = new OffsetCurve3d(spline, new(0, 0, 2), .25);
        var trimmed = offset.Trim(new(.125, .75));
        var reversed = trimmed.Reverse();
        foreach (var (name, knots) in new[]
        {
            ("forward", offset.GetKnotsWithMultiplicity()), ("trimmed", trimmed.GetKnotsWithMultiplicity()),
            ("reversed", reversed.GetKnotsWithMultiplicity()),
            ("reversed-filter", reversed.GetKnotsWithMultiplicity(new(.375, .625))),
        })
        {
            var actual = knots.Where(knot => knot.Multiplicity > 0).ToArray();
            var native = reference[name];
            await Assert.That(actual.Length).IsEqualTo(native.Length / 2).Because(name);
            for (var i = 0; i < actual.Length; i++)
            {
                await Assert.That(actual[i].Parameter).IsEqualTo(native[2 * i]).Because(name);
                await Assert.That(actual[i].Multiplicity).IsEqualTo((int)native[2 * i + 1]).Because(name);
            }
        }
        var trimmedKnots = reversed.GetKnotsWithMultiplicity();
        await Assert.That(trimmedKnots[0]).IsEqualTo((.125, 0));
        await Assert.That(trimmedKnots[^1]).IsEqualTo((.75, 0));
        var nested = new OffsetCurve3d(reversed, new(0, 0, 1), -.1).Reverse();
        await Assert.That(nested.GetKnotsWithMultiplicity()).IsEquivalentTo(trimmed.GetKnotsWithMultiplicity());
    }

    /// <summary>Checks position and derivative parity after reversing the offset trace.</summary>
    [Test]
    public async Task Should_reverse_odd_derivatives_on_the_same_offset_trace()
    {
        var reference = await ReadReference();
        var spline = new BSplineCurve(2, [default, new(.5, 0, 0), new(1, 1, 0)], [0, 0, 0, 1, 1, 1]);
        var offset = new OffsetCurve3d(spline, new(0, 0, 1), .25);
        foreach (var (name, jet) in new[]
        {
            ("jet-forward", offset.EvaluateJet(.375)),
            ("jet-reversed", offset.Reverse().EvaluateJet(.625)),
        })
        {
            var expected = reference[name];
            var actual = new[] { jet.Position.X, jet.Position.Y, jet.Position.Z,
                jet.FirstDerivative.X, jet.FirstDerivative.Y, jet.FirstDerivative.Z,
                jet.SecondDerivative.X, jet.SecondDerivative.Y, jet.SecondDerivative.Z };
            for (var i = 0; i < actual.Length; i++)
                await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(1e-13).Because(name);
        }
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("offset_curve_knots", "TEDTOOLKIT_OFFSET_CURVE_KNOTS_REFERENCE");
}
