namespace TedToolkit.Geometry.Tests;

internal sealed class StraightTangentRibTests
{
    private static readonly Point3d Start = new(-.5, 0, 0);
    private static readonly Point3d Other = new(.5, 1, 0);

    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_build_the_native_unbumped_rib_and_its_two_paired_parameter_lines(bool reverse, bool swap)
    {
        var fillet = Fillet(swap);
        var end = End();
        await Assert.That(ExactRoundBuilder.TryCreateStraightTangentRib(fillet, end, Start, Other,
            out var rib, out var failure, reverse: reverse)).IsTrue();
        await Assert.That(failure).IsNull();
        await Assert.That(rib!.Bound).IsLessThanOrEqualTo(1e-5);
        foreach (var t in new[] { 0d, .125, .5, .875, 1 })
        {
            var v = reverse ? 1 - t : t;
            var spatial = new Point3d(v - .5, v, 0);
            var a = rib.FilletTrim.Evaluate(t);
            var b = rib.EndTrim.Evaluate(t);
            await Assert.That(rib.Curve.Evaluate(t)).IsEqualTo(spatial);
            await Assert.That(fillet.Evaluate(a.X, a.Y).OffsetFrom(spatial).Length).IsLessThan(1e-9);
            await Assert.That(end.Evaluate(b.X, b.Y).OffsetFrom(spatial).Length).IsLessThan(1e-9);
        }
    }

    [Test]
    public async Task Should_use_the_other_rail_only_for_orientation_of_a_stopped_segment()
    {
        var fillet = Fillet();
        var end = End();
        var orient = new Point3d(.75, 1, 0);
        var stop = new Point3d(-.125, .375, 0);
        await Assert.That(ExactRoundBuilder.TryCreateStraightTangentRib(fillet, end, Start, orient,
            out _, out var off)).IsFalse();
        await Assert.That(off).IsNull();
        await Assert.That(ExactRoundBuilder.TryCreateStraightTangentRib(fillet, end, Start, orient,
            out var rib, out var failure, stop)).IsTrue();
        await Assert.That(failure).IsNull();
        await Assert.That(rib!.Curve.End).IsEqualTo(stop);
        await Assert.That(ExactRoundBuilder.TryCreateStraightTangentRib(fillet, end, Start, Other,
            out _, out failure, Start)).IsFalse();
        await Assert.That(failure).IsNull();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_identify_a_tangent_end_with_no_finite_projective_foot(bool onEnd)
    {
        var bad = new HomogeneousBSplineSurface(1, 1,
            [new(new(1, 0, 0), 0), new(new(0, 1, 0), 0), new(new(0, 0, 1), 0), new(new(1, 1, 1), 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        ISurface3d fillet = onEnd ? Fillet() : bad;
        ISurface3d end = onEnd ? bad : End();
        await Assert.That(ExactRoundBuilder.TryCreateStraightTangentRib(fillet, end, Start, Other,
            out var rib, out var failure, tolerance: .003)).IsFalse();
        await Assert.That(rib).IsNull();
        await Assert.That(failure!.Value).IsEqualTo(new TangentRibDropFailure(TangentRibPoint.TangentEnd, onEnd, .003));
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_report_the_point_that_has_no_representable_foot_distance(bool atStop)
    {
        var ordinary = Fillet();
        var fillet = new HomogeneousBSplineSurface(1, 1, ordinary.ControlPoints.ToArray()
            .Select(p => HomogeneousPoint3d.FromCartesian(p)).ToArray(), ordinary.KnotsU, ordinary.KnotsV);
        var distant = new Point3d(double.MaxValue, double.MaxValue, double.MaxValue);
        await Assert.That(ExactRoundBuilder.TryCreateStraightTangentRib(fillet, End(), Start,
            atStop ? Other : distant, out _, out var failure, atStop ? distant : null)).IsFalse();
        await Assert.That(failure!.Value).IsEqualTo(new TangentRibDropFailure(
            atStop ? TangentRibPoint.Stop : TangentRibPoint.OtherEnd, false, 1e-5));
    }

    private static BSplineSurface Fillet(bool swap = false) => swap
        ? Patch(new(-1, 0, 0), new(-1, 1, 0), new(1, 0, 0), new(1, 1, 0))
        : Patch(new(-1, 0, 0), new(1, 0, 0), new(-1, 1, 0), new(1, 1, 0));

    private static BSplineSurface End() =>
        Patch(new(-.5, 0, -1), new(-.5, 0, 1), new(.5, 1, -1), new(.5, 1, 1));

    private static BSplineSurface Patch(Point3d a, Point3d b, Point3d c, Point3d d) =>
        new(1, 1, [a, b, c, d], [0, 0, 1, 1], [0, 0, 1, 1]);
}
