namespace TedToolkit.Geometry.Tests;

internal sealed class SsiHomogeneousRefinementTests
{
    /// <summary>Verifies homogeneous insertion and active end clamping with signed and zero weights.</summary>
    [Test]
    [Arguments("geom3-signed-insert", false)]
    [Arguments("geom3-signed-clamp", true)]
    public async Task Should_match_the_pinned_homogeneous_knot_and_control_net(string name, bool clamp)
    {
        double[] weights = [.75, 1.3, 1, 0, -.35, .95, 1.2];
        var controls = weights.Select((w, i) => new HomogeneousPoint3d(new(.6 * i - 1, .15 * i * i, .4 - .2 * i), w)).ToArray();
        var original = new HomogeneousBSplineCurve(3, controls, [-2, -.5, .2, .2, .65, .65, 1.1, 1.6, 1.6, 2.7, 4]);
        var refined = original.InsertKnot(.65).InsertKnot(1.4);
        if (clamp)
            refined = refined.Extract(new(original.DomainStart, original.DomainEnd));

        var expected = (await SplineImplicitFieldTests.ReadObservations())[name];
        var knotCount = (int)expected[0];
        await Assert.That(refined.Knots.SequenceEqual(expected.AsSpan(1, knotCount))).IsTrue();
        var at = 1 + knotCount;
        for (var i = 0; i < refined.ControlPoints.Length; i++, at += 4)
            await CheckHomogeneous(refined.ControlPoints[i], new(new(expected[at], expected[at + 1], expected[at + 2]), expected[at + 3]));
        await Assert.That(at).IsEqualTo(expected.Length);
        var stations = new ParameterInterval(original.DomainStart, original.DomainEnd);
        for (var i = 0; i <= 32; i++)
        {
            var t = stations.Evaluate(i / 32d);
            await CheckHomogeneous(refined.EvaluateHomogeneousDerivatives(t, []), original.EvaluateHomogeneousDerivatives(t, []));
        }
    }

    private static async Task CheckHomogeneous(HomogeneousPoint3d actual, HomogeneousPoint3d expected)
    {
        await Assert.That(actual.Numerator.Subtract(expected.Numerator).Length).IsLessThanOrEqualTo(8e-14);
        await Assert.That(actual.Weight).IsEqualTo(expected.Weight).Within(8e-14);
    }
}
