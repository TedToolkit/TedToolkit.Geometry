using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class LoftCurveColumnTests
{
    [Test]
    public async Task Should_share_near_knots_by_retiming_both_geometric_spans()
    {
        const double firstBreak = .4;
        const double secondBreak = .4000004;
        const double mean = (firstBreak + secondBreak) / 2;
        var a = Polyline(0, firstBreak);
        var b = Polyline(4, secondBreak);
        var result = BSplineCurve.UnifyLoftCurveColumn([a, b]);

        await Assert.That(result[0].Knots.SequenceEqual([0, 0, mean, 1, 1])).IsTrue();
        await Assert.That(result[1].Knots.SequenceEqual(result[0].Knots)).IsTrue();
        await Assert.That(result[0].ControlPoints.SequenceEqual(a.ControlPoints)).IsTrue();
        await Assert.That(result[1].ControlPoints.SequenceEqual(b.ControlPoints)).IsTrue();
        foreach (var u in new[] { 0d, .25, .5, .75, 1 })
        {
            await Assert.That(result[0].Evaluate(u * mean).OffsetFrom(a.Evaluate(u * firstBreak)).Length).IsLessThan(1e-12);
            await Assert.That(result[1].Evaluate(double.Lerp(mean, 1, u))
                .OffsetFrom(b.Evaluate(double.Lerp(secondBreak, 1, u))).Length).IsLessThan(1e-12);
        }
    }

    [Test]
    public async Task Should_preserve_two_nearby_distinct_knots_from_one_input()
    {
        const double first = .45;
        const double next = .4500005;
        const double peer = .4500002;
        var split = new BSplineCurve(1, [default, new(3, 1, 0), new(4, -1, 0), new(9, 0, 0)], [0, 0, first, next, 1, 1]);
        var result = BSplineCurve.UnifyLoftCurveColumn([split, Polyline(3, peer)]);

        var mean = (first + peer) / 2;
        await Assert.That(result[0].Knots.SequenceEqual([0, 0, mean, next, 1, 1])).IsTrue();
        await Assert.That(result[1].Knots.SequenceEqual(result[0].Knots)).IsTrue();
        await Assert.That(result[0].Evaluate(mean)).IsEqualTo(split.Evaluate(first));
        await Assert.That(result[0].Evaluate(next)).IsEqualTo(split.Evaluate(next));
    }

    [Test]
    public async Task Should_elevate_and_refine_mixed_portable_curves_without_shifting_distant_stations()
    {
        var polyline = Polyline(0, .55).Reparameterize(new(-1, 3));
        var rational = new BSplineCurve(2, [new(2, 0, 4), new(2, 2, 4), new(0, 2, 4)],
            [10, 10, 10, 18, 18, 18], [1, Math.Sqrt(.5), 1]);
        var records = BrepOperations.UnifyLoftCurveColumn([
            (SplineCurveRecord)CurveConverter.ToRecord(polyline), (SplineCurveRecord)CurveConverter.ToRecord(rational)]);
        var a = (BSplineCurve)CurveConverter.ToKernel(records[0]);
        var b = (BSplineCurve)CurveConverter.ToKernel(records[1]);

        await Assert.That(a.Degree).IsEqualTo(2);
        await Assert.That(b.Degree).IsEqualTo(2);
        await Assert.That(a.Knots.SequenceEqual(b.Knots)).IsTrue();
        await Assert.That(a.DomainStart).IsEqualTo(0);
        await Assert.That(a.DomainEnd).IsEqualTo(1);
        await Assert.That(a.Knots[3]).IsEqualTo(.55).Within(1e-14);
        for (var i = 0; i <= 8; i++)
        {
            var u = i / 8d;
            await Assert.That(a.Evaluate(u).OffsetFrom(polyline.Evaluate(double.Lerp(-1, 3, u))).Length).IsLessThan(1e-12);
            await Assert.That(b.Evaluate(u).OffsetFrom(rational.Evaluate(double.Lerp(10, 18, u))).Length).IsLessThan(1e-12);
        }
    }

    [Test]
    public async Task Should_preserve_an_already_compatible_unit_basis_and_refuse_an_interior_break()
    {
        var unit = Polyline(0, .5);
        var aligned = BSplineCurve.UnifyLoftCurveColumn([unit, Polyline(2, .5).Reparameterize(new(2, 4))]);
        await Assert.That(ReferenceEquals(unit, aligned[0])).IsTrue();
        await Assert.That(aligned[1].Knots.SequenceEqual(unit.Knots)).IsTrue();
        var discontinuous = BSplineCurve.FromControlNet(1, [default, new(1, 0, 0), new(2, 0, 0), new(3, 0, 0)],
            [0, 0, .5, .5, 1, 1]);
        await Assert.That(() => BSplineCurve.UnifyLoftCurveColumn([discontinuous])).Throws<ArgumentException>();
    }

    private static BSplineCurve Polyline(double z, double joint) =>
        new(1, [new(0, 0, z), new(4, 2, z), new(8, 0, z)], [0, 0, joint, 1, 1]);
}
