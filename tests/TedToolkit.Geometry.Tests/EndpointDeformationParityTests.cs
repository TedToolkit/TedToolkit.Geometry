namespace TedToolkit.Geometry.Tests;

internal sealed class EndpointDeformationParityTests
{
    // SolidCore nurbs/b_spline_curve_n_lib.rs::
    // deform_keeps_the_side_of_a_kept_tangent_and_reads_a_rational_tangent_from_its_points.
    [Test]
    public async Task Should_translate_a_retained_tangent_without_turning_the_bend_over()
    {
        var curve = new BSplineCurve(3,
            [new(0, 0, 0), new(1, 1, 0), new(2, 1.5, 0), new(3, 1.5, 0), new(4, 1, 0), new(5, 0, 0)],
            Knots());
        var before = curve.EvaluateJet(0);
        await Assert.That(before.FirstDerivative.Cross(before.SecondDerivative).Z).IsEqualTo(-121.5).Within(1e-9);

        var deformed = curve.DeformEndpoints(new(new(0, .1, 0), new(1, 1, 0)));
        var after = deformed.EvaluateJet(0);
        await Assert.That(after.Position.OffsetFrom(new(0, .1, 0)).Length).IsLessThanOrEqualTo(1e-12);
        await Assert.That(after.FirstDerivative.Subtract(before.FirstDerivative).Length).IsLessThanOrEqualTo(1e-9);
        await Assert.That(after.SecondDerivative.Subtract(before.SecondDerivative).Length).IsLessThanOrEqualTo(1e-9);
        await Assert.That(deformed.Evaluate(1).OffsetFrom(curve.Evaluate(1)).Length).IsLessThanOrEqualTo(1e-12);
    }

    [Test]
    public async Task Should_rotate_the_cartesian_tangent_of_a_rational_endpoint()
    {
        var curve = new BSplineCurve(3,
            [new(5, 5, 0), new(6, 5, 0), new(7, 6, 0), new(8, 6, 0), new(9, 5, 0), new(10, 5, 0)],
            Knots(), [1, 3, 1, 1, 1, 1]);
        await CheckDirection(curve.EvaluateJet(0).FirstDerivative, new(1, 0, 0), 1e-12);

        var deformed = curve.DeformEndpoints(new(TangentDirection: new(0, 1, 0)));
        var after = deformed.EvaluateJet(0);
        await CheckDirection(after.FirstDerivative, new(0, 1, 0), 1e-12);
        await Assert.That(after.Position.OffsetFrom(new(5, 5, 0)).Length).IsLessThanOrEqualTo(1e-12);
    }

    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_turn_a_short_target_tangent_without_flattening_the_end(bool atStart)
    {
        var curve = new BSplineCurve(3,
            [new(0, 0, 0), new(1, 0, 0), new(2, 1, 0), new(3, 1, 0), new(4, 0, 0), new(5, 0, 0)],
            Knots());
        var target = new CurveEndpointTarget(TangentDirection: new(0, 0, 1e-12));
        var deformed = atStart ? curve.DeformEndpoints(start: target) : curve.DeformEndpoints(end: target);
        var jet = deformed.EvaluateJet(atStart ? 0 : 1, atStart ? SplineKnotSide.Right : SplineKnotSide.Left);
        await CheckDirection(jet.FirstDerivative, new(0, 0, 1), 1e-9);
        await Assert.That(jet.FirstDerivative.Cross(jet.SecondDerivative).Length).IsGreaterThan(1d);
    }

    private static async Task CheckDirection(Vector3d actual, Vector3d expected, double tolerance)
    {
        await Assert.That(actual.TryNormalizeDirection(out var unit)).IsTrue();
        await Assert.That(unit.Subtract(expected).Length).IsLessThanOrEqualTo(tolerance);
    }

    private static double[] Knots() => [0, 0, 0, 0, 1d / 3, 2d / 3, 1, 1, 1, 1];
}
