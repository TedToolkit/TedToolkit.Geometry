namespace TedToolkit.Geometry.Tests;

internal sealed class ScrewOverlapArrangementTests
{
    [Test]
    public async Task Should_match_the_native_trapezoid_flanks_and_exposed_cap()
    {
        var r = 3.4 / .55;
        var parameter = (8 - r) / 2;
        var profile = Polygon([(-1.3, 8), (-.7, 8), (-.15, 6), (-1.85, 6)]);
        var overlap = Arrange(profile, 1.6, 8);
        await Assert.That(overlap).IsNotNull();
        await Assert.That(overlap!.Reach).IsEqualTo(1);
        var outside = ScrewArcExposure.Outside;
        var inside = ScrewArcExposure.Inside;
        var same = ScrewArcExposure.SameSide;
        var expected = new[]
        {
            (0, 0d, 1d, outside, outside),
            (1, 0d, parameter, outside, outside),
            (1, parameter, 1d, inside, outside),
            (2, 0d, .1 / 1.7, same, outside),
            (2, .1 / 1.7, 1.6 / 1.7, outside, outside),
            (2, 1.6 / 1.7, 1d, outside, same),
            (3, 0d, 1 - parameter, outside, inside),
            (3, 1 - parameter, 1d, outside, outside),
        };
        await Assert.That(overlap.Arcs.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < expected.Length; i++)
        {
            var (curve, from, to, plus, minus) = expected[i];
            var arc = overlap.Arcs[i];
            await Assert.That(arc.Curve).IsEqualTo(curve);
            await Assert.That(arc.Parameters.Min).IsEqualTo(from).Within(1e-12);
            await Assert.That(arc.Parameters.Max).IsEqualTo(to).Within(1e-12);
            await Assert.That(overlap.ClassifyArc(i, 1)).IsEqualTo(plus);
            await Assert.That(overlap.ClassifyArc(i, -1)).IsEqualTo(minus);
        }
        overlap.EnsureClosed(1, 1);
        overlap.EnsureClosed(0, 1);
        overlap.EnsureClosed(1, 0);
        await Assert.That(overlap.IsExposed(2, 1, 1)).IsFalse();
        await Assert.That(overlap.IsExposed(3, 1, 1)).IsTrue();
        await Assert.That(overlap.ReadCap(start: true, wholeTurns: 1).Order().SequenceEqual(
            [(0, 0), (1, 0), (4, 0), (5, 0), (6, 0), (6, 1), (7, 0)])).IsTrue();
    }

    [Test]
    [Arguments(1.0)]
    [Arguments(.9999995)]
    public async Task Should_identify_opposite_flanks_within_the_native_topology_tolerance(double width)
    {
        var section = Arrange(Polygon([(0, 5), (width, 5), (width, 6), (0, 6)]), 1, 3);
        await Assert.That(section).IsNotNull();
        await Assert.That(section!.Reach).IsEqualTo(1);
        await Assert.That(section.Arcs.Length).IsEqualTo(4);
        await Assert.That(section.ClassifyArc(1, 1)).IsEqualTo(ScrewArcExposure.OppositeSide);
        await Assert.That(section.ClassifyArc(3, -1)).IsEqualTo(ScrewArcExposure.OppositeSide);
        section.EnsureClosed(1, 1);
    }

    [Test]
    public async Task Should_leave_a_section_narrower_than_the_pitch_unpartitioned()
    {
        var section = Arrange(Polygon([(-1.3, 8), (-.7, 8), (-.2875, 6.5), (-1.7125, 6.5)]), 1.6, 8);
        await Assert.That(section).IsNull();
    }

    [Test]
    public async Task Should_refuse_exposed_tangency_and_allow_tangency_covered_by_another_turn()
    {
        var touching = Arrange([Round(10, 1)], 2, 3);
        await Assert.That(touching).IsNotNull();
        await Assert.That(touching!.Reach).IsEqualTo(1);
        await Assert.That(() => touching.EnsureClosed(1, 1)).Throws<ArgumentException>();

        var covered = Arrange([Round(20, 2)], 1, 6);
        await Assert.That(covered).IsNotNull();
        await Assert.That(covered!.Reach).IsEqualTo(4);
        covered.EnsureClosed(4, 1);
        covered.EnsureClosed(2, 3);
    }

    private static BSplineCurve Round(double centerRadius, double radius) =>
        new Circle3d(Frame3d.FromPlane(new(0, 1, 0), 0).Translate(new(centerRadius, 0, 0)), radius).ToBSplineCurve();

    private static ScrewOverlapArrangement? Arrange(BSplineCurve[] curves, double pitch, double turns) =>
        ScrewOverlapArrangement.Create(curves, default, new(0, 0, 1), new(1, 0, 0), pitch, turns, 1e-6);

    private static BSplineCurve[] Polygon((double Z, double Radius)[] corners) =>
        [.. Enumerable.Range(0, corners.Length).Select(i =>
        {
            var (az, ar) = corners[i];
            var (bz, br) = corners[(i + 1) % corners.Length];
            return new LineSegment3d(new(ar, 0, az), new(br, 0, bz)).ToBSplineCurve();
        })];
}
