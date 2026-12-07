namespace TedToolkit.Geometry.Tests;

internal sealed class BlendRailTrimTests
{
    [Test]
    [Arguments(true, 1 - 1e-8, 0, 2, 1)]
    [Arguments(false, 1 + 1e-8, 0, 2, 1)]
    [Arguments(true, 1 - 1e-3, 0, 2, 1 - 1e-3)]
    [Arguments(false, 1 + 1e-3, 0, 2, 1 + 1e-3)]
    [Arguments(true, 1 + 1e-8, 0, 2, 1 + 1e-8)]
    [Arguments(false, 1 - 1e-8, 0, 2, 1 - 1e-8)]
    [Arguments(true, 1 - 1e-8, 0, 1, 1 - 1e-8)]
    [Arguments(false, 1 + 1e-8, 1, 2, 1 + 1e-8)]
    public async Task Should_snap_only_to_an_inside_knot_within_the_zone_length(bool atStart, double target, double lo, double hi,
        double cut)
    {
        Point3d[] controls = [new(0, 0, 0), new(1, 0, 0), new(2, 0, 0)];
        var (surface, spline) = MakeSheet(controls);
        var rail = spline.Extract(new(lo, hi));
        var support = new BSplineCurve(1, [new(3, 7, 0), new(7, 7, 0)], [0, 0, 2, 2]);
        Point3d desired = new(target, 0, 0);
        await Assert.That(ExactRoundBuilder.TryTrimBlendRail(surface, rail, support, atStart ? desired : null, atStart ? null : desired,
            1e-6, 1e-6, out var result)).IsTrue();

        var bound = atStart ? result!.Curve.DomainStart : result!.Curve.DomainEnd;
        await Assert.That(bound).IsEqualTo(cut).Within(4e-14);
        var trim = result.BlendParameters;
        var original = result.SupportParameters!;
        await Assert.That(trim.DomainStart).IsEqualTo(result.Curve.DomainStart);
        await Assert.That(original.DomainStart).IsEqualTo(result.Curve.DomainStart);
        await Assert.That(trim.DomainEnd).IsEqualTo(result.Curve.DomainEnd);
        await Assert.That(original.DomainEnd).IsEqualTo(result.Curve.DomainEnd);
        var coordinates = trim.Evaluate(bound);
        await Assert.That(coordinates.X).IsEqualTo(bound).Within(4e-14);
        await Assert.That(coordinates.Y).IsEqualTo(1);
        await Assert.That(original.Evaluate(bound).X).IsEqualTo(3 + 2 * bound).Within(4e-14);
    }

    [Test]
    public async Task Should_keep_the_single_loop_of_an_open_rail_between_visits_to_the_crossing()
    {
        var (surface, rail) = MakeSheet([new(-3, -2, 0), new(1, 2, 0), new(-1, 2, 0), new(3, -2, 0)]);
        var crossing = new Point3d(0, 1, 0);
        await Assert.That(ExactRoundBuilder.TryTrimBlendRail(surface, rail, null, crossing, crossing, 1e-8, 0, out var result)).IsTrue();
        await Assert.That(result!.Curve.DomainStart).IsEqualTo(.75).Within(1e-12);
        await Assert.That(result.Curve.DomainEnd).IsEqualTo(2.25).Within(1e-12);

        var (closedSurface, closedRail) = MakeSheet([new(0, 0, 0), new(2, 0, 0), new(1, 1, 0), new(0, 0, 0)]);
        await Assert.That(ExactRoundBuilder.TryTrimBlendRail(closedSurface, closedRail, null, default(Point3d), default(Point3d),
            1e-8, 0, out var closed)).IsTrue();
        await Assert.That(ReferenceEquals(closedRail, closed!.Curve)).IsTrue();
    }

    [Test]
    public async Task Should_refuse_rails_or_cuts_outside_the_gap_allowance()
    {
        var (surface, rail) = MakeSheet([default, new(1, 0, 0), new(2, 0, 0)]);
        var wrong = new BSplineCurve(1, [new(0, 0, 1), new(2, 0, 1)], [0, 0, 2, 2]);
        await Assert.That(ExactRoundBuilder.TryTrimBlendRail(surface, wrong, null, null, null, .01, .001, out _)).IsFalse();
        await Assert.That(ExactRoundBuilder.TryTrimBlendRail(surface, rail, null, new Point3d(.3, 0, .02), null, .01, .001, out _)).IsFalse();
        await Assert.That(ExactRoundBuilder.TryTrimBlendRail(surface, rail, null, new Point3d(1.5, 0, 0),
            new Point3d(.3, 0, 0), .01, .001, out _)).IsFalse();
    }

    private static (BSplineSurface Surface, BSplineCurve Rail) MakeSheet(Point3d[] controls)
    {
        var knots = new double[controls.Length + 2];
        var net = new Point3d[controls.Length * 2];
        for (var i = 0; i < controls.Length; i++)
        {
            knots[i + 1] = i;
            net[i * 2] = controls[i].Along(new(0, 0, 1), -3);
            net[i * 2 + 1] = controls[i];
        }
        knots[^1] = controls.Length - 1;
        return (new(1, 1, net, knots, [0, 0, 1, 1]), new(1, controls, knots));
    }
}
