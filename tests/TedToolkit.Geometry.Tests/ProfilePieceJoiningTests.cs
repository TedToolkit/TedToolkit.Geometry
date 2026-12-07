using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class ProfilePieceJoiningTests
{
    [Test]
    public async Task Should_join_the_two_native_quarter_circle_pieces_and_share_their_weights()
    {
        const double w = .7071067811865475244;
        var first = new BSplineCurve(2, [new(2, 0, 0), new(2, 2, 0), new(0, 2, 0)], [2, 2, 2, 5, 5, 5], [1, w, 1]);
        var second = new BSplineCurve(2, [new(0, 2, 0), new(-2, 2, 0), new(-2, 0, 0)], [-4, -4, -4, 1, 1, 1], [2, 2 * w, 2]);
        var record = BrepOperations.JoinProfilePieces([
            (SplineCurveRecord)CurveConverter.ToRecord(first), (SplineCurveRecord)CurveConverter.ToRecord(second)]);
        var joined = (BSplineCurve)CurveConverter.ToKernel(record);

        await Assert.That(joined.Knots.SequenceEqual([0, 0, 0, 1, 1, 2, 2, 2])).IsTrue();
        await Assert.That(joined.Weights.SequenceEqual([1, w, 1, w, 1])).IsTrue();
        await Assert.That(joined.ControlPoints.SequenceEqual([new(2, 0, 0), new(2, 2, 0), new(0, 2, 0), new(-2, 2, 0), new(-2, 0, 0)])).IsTrue();
        await Assert.That(joined.Evaluate(1.5).OffsetFrom(default).Length).IsEqualTo(2).Within(1e-12);
        await Assert.That(joined.EvaluateWithDerivative(1, SplineKnotSide.Left).Derivative
            .Subtract(joined.EvaluateWithDerivative(1, SplineKnotSide.Right).Derivative).Length).IsLessThan(1e-12);
    }

    [Test]
    public async Task Should_join_polynomial_pieces_by_relative_speed_across_two_joints()
    {
        var joined = BSplineCurve.JoinProfilePieces([Cubic(0, 1, 2, 3), Cubic(3, 5, 7, 9), Cubic(9, 12, 15, 18)]);

        await Assert.That(joined.Knots.SequenceEqual([0, 0, 0, 0, 1, 1, 1, 3, 3, 3, 6, 6, 6, 6])).IsTrue();
        foreach (var u in new[] { .5, 1.0, 2.0, 3.0, 4.5 })
        {
            await Assert.That(joined.Evaluate(u).X).IsEqualTo(3 * u).Within(1e-12);
            await Assert.That(joined.EvaluateWithDerivative(u, SplineKnotSide.Left).Derivative.X).IsEqualTo(3).Within(1e-12);
        }
    }

    [Test]
    public async Task Should_use_unit_width_after_a_native_stationary_joint_and_refuse_invalid_pieces()
    {
        var cusp = new BSplineCurve(3, [default, new(3, 1, 0), new(0, 1, 0), new(3, 0, 0)], [0, 0, 0, 0, 1, 1, 1, 1]);
        var joined = BSplineCurve.JoinProfilePieces([cusp.Extract(new(0, .5)), cusp.Extract(new(.5, 1))]);
        await Assert.That(joined.Knots.SequenceEqual([0, 0, 0, 0, 1, 1, 1, 2, 2, 2, 2])).IsTrue();
        await Assert.That(joined.EvaluateWithDerivative(1, SplineKnotSide.Left).Derivative.Length).IsEqualTo(0);
        await Assert.That(joined.EvaluateWithDerivative(1, SplineKnotSide.Right).Derivative.Length).IsEqualTo(0);
        await Assert.That(() => BSplineCurve.JoinProfilePieces([])).Throws<ArgumentException>();
        await Assert.That(() => BSplineCurve.JoinProfilePieces([cusp, new LineSegment3d(new(3, 0, 0), new(4, 0, 0)).ToBSplineCurve()]))
            .Throws<ArgumentException>();
        await Assert.That(() => BSplineCurve.JoinProfilePieces([joined])).Throws<ArgumentException>();
        await Assert.That(() => BSplineCurve.JoinProfilePieces([Cubic(0, 1, 2, 3), Cubic(4, 5, 6, 7)])).Throws<ArgumentException>();
    }

    private static BSplineCurve Cubic(double x0, double x1, double x2, double x3) =>
        new(3, [new(x0, 0, 0), new(x1, 0, 0), new(x2, 0, 0), new(x3, 0, 0)], [5, 5, 5, 5, 8, 8, 8, 8]);
}
