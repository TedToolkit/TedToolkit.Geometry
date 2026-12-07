namespace TedToolkit.Geometry.Tests;

internal sealed class CurveContactProofTests
{
    /// <summary>Replays the one-sided curvature proof and cases where a whole tolerance run or two meetings remain.</summary>
    [Test]
    [Arguments("flat", 5e-13, 1e-12, 1d, .5)]
    [Arguments("bent", 1e-13, 1d, 1d, .5)]
    [Arguments("rational-bent", 1e-13, 1d, .75, .5)]
    [Arguments("two-crossings", -.015625, 1d, 1d, .625)]
    public async Task Should_match_native_touch_isolation(string name, double lift, double curvature, double weight, double parameter)
    {
        var expected = (await ReadReference())[name];
        var line = new LineSegment3d(default, new(1, 0, 0));
        var curve = new BSplineCurve(2,
            [new(0, lift + .25 * curvature, 0), new(.5, lift - .25 * curvature / weight, 0), new(1, lift + .25 * curvature, 0)],
            [0, 0, 0, 1, 1, 1], weight == 1 ? [] : [1, weight, 1]);
        var unit = new ParameterInterval(0, 1);
        var parameters = (parameter, parameter);
        await Assert.That(line.CanCertifyIsolatedTouch(unit, curve, unit, parameters, 1e-5)).IsEqualTo(expected[0] == 1);
        await Assert.That(curve.CanCertifyIsolatedTouch(unit, line, unit, parameters, 1e-5)).IsEqualTo(expected[1] == 1);
    }

    /// <summary>Checks orientation-independent cone separation and the two-meeting numerical-zero regression.</summary>
    [Test]
    public async Task Should_certify_transverse_direction_cones_without_discarding_possible_near_meetings()
    {
        var expected = await ReadReference();
        var unit = new ParameterInterval(0, 1);
        var horizontal = new LineSegment3d(default, new(1, 0, 0));
        var vertical = new LineSegment3d(new(.5, -1, 0), new(.5, 1, 0));
        var reversed = new LineSegment3d(vertical.End, vertical.Start);
        foreach (var (name, line) in new[] { ("crossing", vertical), ("crossing-reversed", reversed), ("coincident", horizontal) })
            await Assert.That(horizontal.CanCertifyAtMostOneMeeting(unit, line, unit)).IsEqualTo(expected[name][0] == 1);

        var floor = new BSplineCurve(2, [default, new(.5, 0, 0), new(1, 1, 0)], [0, 0, 0, 1, 1, 1]);
        const double e = 5e-13;
        var above = new BSplineCurve(2, [new(0, .234375, e), new(.5, -.265625, e), new(1, 1.234375, e)],
            [0, 0, 0, 1, 1, 1]);
        var separation = expected["two-meetings-within-zero"];
        await Assert.That(floor.CanCertifyAtMostOneMeeting(unit, above, unit)).IsEqualTo(separation[0] == 1);
        await Assert.That(above.CanCertifyAtMostOneMeeting(unit, floor, unit)).IsEqualTo(separation[1] == 1);
        var clipped = new ParameterInterval(.3, .7);
        await Assert.That(floor.CanCertifyAtMostOneMeeting(clipped, above, clipped)).IsFalse();
        foreach (var t in new[] { .375, .625 })
            await Assert.That(floor.Evaluate(t).OffsetFrom(above.Evaluate(t)).Length).IsEqualTo(e).Within(1e-15);
    }

    /// <summary>Checks uniqueness by subdividing curves whose full-interval derivative cones overlap.</summary>
    [Test]
    public async Task Should_certify_a_shallow_crossing_and_a_disjoint_pair_after_subdivision()
    {
        var reference = await ReadReference();
        var unit = new ParameterInterval(0, 1);
        var floor = new BSplineCurve(2, [default, new(.5, 0, 0), new(1, 1, 0)], [0, 0, 0, 1, 1, 1]);
        var tilted = new BSplineCurve(2, [new(0, -.01, 0), new(.5, 0, 0), new(1, 1.01, 0)], floor.Knots);
        var lifted = new BSplineCurve(2, [new(0, 0, .25), new(.5, 0, .25), new(1, 1, .25)], floor.Knots);
        // Both tangent cones contain the same direction on these stretches.
        await Assert.That(floor.EvaluateJet(.5).FirstDerivative.Subtract(tilted.EvaluateJet(.49).FirstDerivative).Length)
            .IsLessThanOrEqualTo(1e-14);
        await Assert.That(floor.Evaluate(.5).OffsetFrom(tilted.Evaluate(.5)).Length).IsLessThanOrEqualTo(1e-15);

        foreach (var (name, other) in new[] { ("subdivided-crossing", tilted), ("subdivided-apart", lifted) })
        {
            var expected = reference[name];
            await Assert.That(expected[0]).IsEqualTo(1).Because(name);
            await Assert.That(floor.CanCertifyAtMostOneMeeting(unit, other, unit)).IsEqualTo(expected[0] == 1).Because(name);
            await Assert.That(other.CanCertifyAtMostOneMeeting(unit, floor, unit)).IsEqualTo(expected[1] == 1).Because(name);
        }
    }

    /// <summary>Checks a single conic contact in clipped arcs and two meetings in the full circles.</summary>
    [Test]
    public async Task Should_certify_conic_uniqueness_only_on_the_monotone_contact_stretch()
    {
        var reference = await ReadReference();
        var first = new Ellipse3d(Frame3d.Identity, 1, 1);
        if (!Ellipse3d.TryCreate(new(.05, 0, 0), 1, 1, out var second))
            throw new InvalidOperationException("The translated conic fixture could not be constructed.");

        var whole = new ParameterInterval(0, Math.Tau);
        foreach (var (name, a, b) in new[]
        {
            ("conic-single", new ParameterInterval(.3, 2.9), new ParameterInterval(.4, 2.6)),
            ("conic-double", whole, whole),
        })
        {
            var expected = reference[name];
            await Assert.That(first.CanCertifyAtMostOneMeeting(a, second, b)).IsEqualTo(expected[0] == 1).Because(name);
            await Assert.That(second.CanCertifyAtMostOneMeeting(b, first, a)).IsEqualTo(expected[1] == 1).Because(name);
        }

        var parameter = Math.Acos(.025);
        var paired = Math.PI - parameter;
        await Assert.That(first.Evaluate(parameter).OffsetFrom(second.Evaluate(paired)).Length).IsLessThanOrEqualTo(1e-14);
        await Assert.That(first.Evaluate(Math.Tau - parameter).OffsetFrom(second.Evaluate(Math.Tau - paired)).Length)
            .IsLessThanOrEqualTo(1e-14);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("curve_contact_proofs", "TEDTOOLKIT_CURVE_CONTACT_PROOFS_REFERENCE");
}
