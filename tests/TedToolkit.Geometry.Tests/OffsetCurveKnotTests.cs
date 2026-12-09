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

    /// <summary>Checks that the seeded drop can use a tangent at an offset cusp while the raw jet remains stationary.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_an_exact_seeded_point_drop_at_an_offset_cusp(bool reversed)
    {
        // As in SolidCore's evolute test, the offset distance equals the source's radius of curvature.
        // These dyadic controls make the two first-derivative terms cancel exactly at source parameter .75.
        var source = new BSplineCurve(2, [new(0, 6.5390625, 0), new(2, -3.6796875, 0), new(4, 1.7265625, 0)],
            [0, 0, 0, 1, 1, 1]);
        var offset = new OffsetCurve3d(source, new(0, 0, 1), -1);
        if (reversed)
            offset = offset.Reverse();
        var parameter = reversed ? .25 : .75;
        var side = reversed ? SplineKnotSide.Right : SplineKnotSide.Left;
        var jet = offset.EvaluateJet(parameter, side);
        await Assert.That(jet.FirstDerivative).IsEqualTo(default(Vector3d));
        await Assert.That(jet.SecondDerivative).IsEqualTo(new Vector3d(45, 33.75, 0));
        await Assert.That(BSplineCurve.GetLocalPointJet(offset, parameter, side))
            .IsEqualTo((jet.Position, jet.FirstDerivative, jet.SecondDerivative));

        var solution = offset.DropPoint(jet.Position, new(InitialParameter: parameter)).Solution;
        await Assert.That(solution.HasValue).IsTrue();
        var hit = solution.GetValueOrDefault();
        await Assert.That(hit.Parameters).IsEqualTo(new ParameterInterval(parameter));
        await Assert.That(hit.Point).IsEqualTo(jet.Position);
        await Assert.That(hit.Distance).IsEqualTo(0d);

        var stabilized = BSplineCurve.GetLocalPointJet(offset, parameter, side, stabilizeOffsetTangent: true);
        var size = Math.Max(Math.Abs(jet.Position.X), Math.Abs(jet.Position.Y));
        await Assert.That(stabilized.Tangent.Length).IsEqualTo(1.1e-12 * (1 + size)).Within(1e-24);
        await Assert.That(stabilized.Tangent.Dot(jet.SecondDerivative)).IsLessThan(0d);

        var regularParameter = reversed ? .30 : .70;
        var regular = offset.EvaluateJet(regularParameter, side);
        await Assert.That(BSplineCurve.GetLocalPointJet(offset, regularParameter, side, stabilizeOffsetTangent: true))
            .IsEqualTo((regular.Position, regular.FirstDerivative, regular.SecondDerivative));

        if (reversed)
        {
            // Just inside this left end the offset heads along the second derivative.
            var trimmed = offset.Trim(new(parameter, .625));
            var snapped = trimmed.DropPoint(jet.Position, new(DistanceTolerance: 1e-6,
                InitialParameter: parameter, InwardDirection: jet.SecondDerivative)).Solution;
            await Assert.That(snapped.HasValue).IsTrue();
            await Assert.That(snapped.GetValueOrDefault().Parameters).IsEqualTo(new ParameterInterval(parameter));
        }
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("offset_curve_knots", "TEDTOOLKIT_OFFSET_CURVE_KNOTS_REFERENCE");
}
