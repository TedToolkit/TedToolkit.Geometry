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

    [Test]
    [Arguments(true, 0d)]
    [Arguments(true, 1e-13)]
    [Arguments(false, 0d)]
    [Arguments(false, 1e-13)]
    public async Task Should_keep_the_native_Y_reference_for_nearly_antiparallel_tangents(bool atStart, double transverse)
    {
        // At this angle the normalized tangent cross product is below SolidCore's
        // squared zero, and even an axis with a large Y component tries Y first.
        Point3d[] points = [new(0, 0, 0), new(1, 4, 0), new(2, 5, 0), new(3, 5, 0), new(4, 4, 0), new(5, 0, 0)];
        if (!atStart)
            points = points.Reverse().Select(point => new Point3d(-point.X, -point.Y, -point.Z)).ToArray();
        var curve = new BSplineCurve(3, points, Knots());
        var direction = new Vector3d(-1, -4, transverse);
        var target = new CurveEndpointTarget(TangentDirection: direction);
        var parameter = atStart ? 0d : 1d;
        var side = atStart ? SplineKnotSide.Right : SplineKnotSide.Left;
        var before = curve.EvaluateJet(parameter, side);
        var deformed = atStart ? curve.DeformEndpoints(start: target) : curve.DeformEndpoints(end: target);
        var after = deformed.EvaluateJet(parameter, side);
        _ = direction.TryNormalizeDirection(out var expected);

        await CheckDirection(after.FirstDerivative, expected, 1e-12);
        var bend = before.FirstDerivative.Cross(before.SecondDerivative).Z;
        await Assert.That(bend).IsEqualTo(atStart ? -729d : 729d).Within(1e-9);
        await Assert.That(after.FirstDerivative.Cross(after.SecondDerivative).Z).IsEqualTo(bend).Within(1e-8);
    }

    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_use_the_native_failed_axis_for_a_target_below_the_direction_threshold(bool atStart)
    {
        // A specified nonzero target below 1e-12 fails native MakeUnitOrthoVectors.
        // Its X output is then +Z, with the initial Y axis negated by tangent_frames.
        var curve = new BSplineCurve(3,
            [new(0, 0, 0), new(1, 0, 0), new(2, 1, 0), new(3, 1, 0), new(4, 0, 0), new(5, 0, 0)],
            Knots());
        var target = new CurveEndpointTarget(TangentDirection: new(0, 5e-13, 0));
        var deformed = atStart ? curve.DeformEndpoints(start: target) : curve.DeformEndpoints(end: target);
        var jet = deformed.EvaluateJet(atStart ? 0 : 1, atStart ? SplineKnotSide.Right : SplineKnotSide.Left);
        await CheckDirection(jet.FirstDerivative, new(0, 0, 1), 1e-12);
    }

    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_keep_the_native_partial_frame_at_a_stationary_endpoint(bool atStart)
    {
        // A zero original control edge leaves a partial frame: X=Z, Y=Y.
        // The prescribed +X target yields X=X, Y=-Y, taking the old +X bend to +Z.
        var curve = new BSplineCurve(3,
            [new(0, 0, 0), new(0, 0, 0), new(1, 0, 0), new(2, 0, 0), new(3, 0, 0), new(3, 0, 0)],
            Knots());
        var target = new CurveEndpointTarget(TangentDirection: new(1, 0, 0));
        var parameter = atStart ? 0d : 1d;
        var side = atStart ? SplineKnotSide.Right : SplineKnotSide.Left;
        var before = curve.EvaluateJet(parameter, side);
        var deformed = atStart ? curve.DeformEndpoints(start: target) : curve.DeformEndpoints(end: target);
        var after = deformed.EvaluateJet(parameter, side);

        await Assert.That(before.FirstDerivative.Length).IsEqualTo(0);
        await Assert.That(Math.Abs(before.SecondDerivative.X)).IsGreaterThan(1d);
        await Assert.That(after.FirstDerivative.Length).IsLessThanOrEqualTo(1e-12);
        await Assert.That(after.SecondDerivative.Subtract(new(0, 0, before.SecondDerivative.X)).Length).IsLessThanOrEqualTo(1e-9);
    }

    [Test]
    public async Task Should_reject_an_explicitly_zero_target_under_the_public_managed_contract()
    {
        var curve = new BSplineCurve(3,
            [new(0, 0, 0), new(1, 0, 0), new(2, 1, 0), new(3, 1, 0), new(4, 0, 0), new(5, 0, 0)],
            Knots());
        await Assert.That(() => curve.DeformEndpoints(new(TangentDirection: default(Vector3d)))).Throws<ArgumentException>();
    }

    private static async Task CheckDirection(Vector3d actual, Vector3d expected, double tolerance)
    {
        await Assert.That(actual.TryNormalizeDirection(out var unit)).IsTrue();
        await Assert.That(unit.Subtract(expected).Length).IsLessThanOrEqualTo(tolerance);
    }

    private static double[] Knots() => [0, 0, 0, 0, 1d / 3, 2d / 3, 1, 1, 1, 1];
}
