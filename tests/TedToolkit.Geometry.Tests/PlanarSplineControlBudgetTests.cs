using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class PlanarSplineControlBudgetTests
{
    /// <summary>Compares the clamped pieces, all projected controls and weights, and their shared endpoints.</summary>
    [Test]
    [Arguments(3)]
    [Arguments(4)]
    [Arguments(8)]
    public async Task Should_partition_at_existing_knots_to_satisfy_the_control_budget(int limit)
    {
        var source = CreateRecord();
        var original = UvCurveConverter.ToKernel(source);
        var native = (await CurvatureSampleReference.Read())[$"planar-spline-split-{limit}"];
        var pieces = CurveOperations.SplitControlSpline(source, limit);
        await Assert.That(pieces.Length).IsEqualTo((int)native[0]);
        var next = 1;
        HomogeneousSplineCurve2dRecord? previous = null;
        foreach (var piece in pieces.Cast<HomogeneousSplineCurve2dRecord>())
        {
            var count = (int)native[next++];
            await Assert.That(piece.Controls.Length).IsEqualTo(count);
            await Assert.That(count).IsLessThanOrEqualTo(limit);
            await Assert.That(piece.Knots.Length).IsEqualTo(count + 3);
            foreach (var knot in piece.Knots)
                await Assert.That(knot).IsEqualTo(native[next++]);
            foreach (var control in piece.Controls)
            {
                await Assert.That(control.Numerator.X / control.Weight).IsEqualTo(native[next++]).Within(2e-13);
                await Assert.That(control.Numerator.Y / control.Weight).IsEqualTo(native[next++]).Within(2e-13);
                await Assert.That(control.Weight).IsEqualTo(native[next++]).Within(2e-13);
            }
            if (previous is not null)
            {
                await Assert.That(previous.Knots[^1]).IsEqualTo(piece.Knots[0]);
                await Assert.That(previous.Controls[^1]).IsEqualTo(piece.Controls[0]);
            }
            var geometry = UvCurveConverter.ToKernel(piece);
            var interval = new ParameterInterval(geometry.DomainStart, geometry.DomainEnd);
            foreach (var fraction in new[] { 0d, .15, .4, .8, 1d })
            {
                var t = interval.Evaluate(fraction);
                await Assert.That(geometry.Evaluate(t).DistanceTo(original.Evaluate(t))).IsLessThan(2e-13);
            }
            previous = piece;
        }
        await Assert.That(next).IsEqualTo(native.Length);
    }

    /// <summary>Checks that the two sides of a positional break remain distinct after partition.</summary>
    [Test]
    public async Task Should_keep_both_positions_at_a_full_multiplicity_knot()
    {
        var curve = BSplineCurve.FromControlNet(1, [default, new(1, 0, 0), new(4, 0, 0), new(7, 0, 0)], [0, 0, 1, 1, 2, 2]);
        var parts = curve.SplitByControlBudget(6);
        await Assert.That(parts.Length).IsEqualTo(2);
        await Assert.That(parts[0].Evaluate(1)).IsEqualTo(new Point3d(1, 0, 0));
        await Assert.That(parts[1].Evaluate(1)).IsEqualTo(new Point3d(4, 0, 0));
    }

    /// <summary>Checks rejection of a budget below the degree plus one.</summary>
    [Test]
    public async Task Should_refuse_budget_smaller_than_one_span()
    {
        var native = (await CurvatureSampleReference.Read())["planar-spline-split-invalid"];
        await Assert.That(native[0]).IsEqualTo(1d);
        await Assert.That(() => CurveOperations.SplitControlSpline(CreateRecord(), 2)).Throws<ArgumentOutOfRangeException>();
    }

    private static HomogeneousSplineCurve2dRecord CreateRecord()
    {
        double[] weights = [1, 2, 3, 1, .5, 2.5, 1.5, 1];
        var controls = weights.Select((w, i) => new HomogeneousCoordinate2(new(w * i, w * ((i * i + 1) % 5)), w));
        return new(2, [.. controls], [-2, -2, -2, -1, 0, 0, 1, 3, 4, 4, 4]);
    }
}
