namespace TedToolkit.Geometry.Tests;

internal sealed class RoundRailStationTests
{
    private static readonly ParameterInterval ClosedDomain = new(0, 4);
    private static readonly BSplineCurve Guide = new(1,
        [default, new(1, 0, 0), new(1, 1, 0), new(0, 1, 0), default], [0, 0, 1, 2, 3, 4, 4]);
    private static readonly BSplineCurve FirstChart = new(1, [new(0, 2, 0), new(4, 2, 0)], [0, 0, 4, 4]);
    private static readonly BSplineCurve SecondChart = new(1, [new(0, -2, 0), new(8, -2, 0)], [0, 0, 4, 4]);

    [Test]
    [Arguments("split-off", .5, true)]
    [Arguments("no-wrap", 6, false)]
    public async Task Should_detect_a_split_off_end_crossing_the_seam_in_either_chart(string name, double last, bool crossesSeam)
    {
        RoundRailEnd[] ends = [FirstEnd(2, false), new(new(last, -2.2, 0), false, false, SecondChart), FirstEnd(1, true)];
        await CompareNative(name, Guide, ClosedDomain, true, ends, [2, 0, 1], crossesSeam ? 1 : 0);
    }

    [Test]
    public async Task Should_keep_the_first_near_duplicate_and_still_detect_the_discarded_ends_seam_crossing()
    {
        RoundRailEnd[] ends =
        [
            FirstEnd(.9999995, true) with { IsPrimaryRail = false },
            FirstEnd(1, true),
            FirstEnd(.99999975, false) with { IsPrimaryRail = false },
            FirstEnd(2, false),
        ];
        await CompareNative("merged-end", Guide, ClosedDomain, true, ends, [3, 0], 1);
    }

    [Test]
    public async Task Should_preserve_the_authored_seam_side_and_use_the_upper_copy_for_a_spatial_end()
    {
        RoundRailEnd[] authored = [FirstEnd(3.5, true), new(new(0, -2.5, 0), false, false, SecondChart)];
        await CompareNative("authored-seam", Guide, ClosedDomain, true, authored, [0, 1], 1);
        RoundRailEnd[] spatial = [new(new(-.1, .5, 0), true, true), new(default, false, false)];
        await CompareNative("spatial-seam", Guide, ClosedDomain, true, spatial, [0, 1], 0);
    }

    [Test]
    public async Task Should_extend_both_ends_along_the_tangent_of_an_open_guide()
    {
        var open = new BSplineCurve(1, [new(5, 2, 0), new(13, 2, 0)], [2, 2, 6, 6]);
        RoundRailEnd[] ends = [new(new(15, 2.25, 0), false, true), new(new(3, 2.25, 0), true, true), new(new(8, 2.25, 0), false, false)];
        await CompareNative("open-extension", open, new(2, 6), false, ends, [1, 2, 0], 0);
    }

    [Test]
    public async Task Should_refuse_empty_input_and_leave_split_off_only_stations_in_guide_order()
    {
        var found = ExactRoundBuilder.TryPlanRoundRailStations(Guide, ClosedDomain, true, [], out var empty);
        await Assert.That(found).IsFalse();
        await Assert.That(empty).IsNull();

        RoundRailEnd[] ends = [FirstEnd(2, true) with { IsPrimaryRail = false }, FirstEnd(.25, false) with { IsPrimaryRail = false }];
        found = ExactRoundBuilder.TryPlanRoundRailStations(Guide, ClosedDomain, true, ends, out var plan);
        await Assert.That(found).IsTrue();
        await Assert.That(plan!.CrossesSeam).IsFalse();
        var stations = plan.Stations.ToArray();
        await Assert.That(stations[0].EndIndex).IsEqualTo(1);
        await Assert.That(stations[1].EndIndex).IsEqualTo(0);
    }

    private static RoundRailEnd FirstEnd(double x, bool start) => new(new(x, 2.25, 0), start, true, FirstChart);

    private static async Task CompareNative(string name, BSplineCurve guide, ParameterInterval domain, bool closed,
        RoundRailEnd[] ends, int[] order, int afterSeamCount)
    {
        var native = await SolidCoreReference.ReadObservations("round_rail_stations", "TEDTOOLKIT_ROUND_RAIL_STATIONS_REFERENCE");
        var expected = native[name];
        await Assert.That(expected.Length).IsEqualTo(ends.Length);
        var found = ExactRoundBuilder.TryPlanRoundRailStations(guide, domain, closed, ends, out var plan);
        await Assert.That(found).IsTrue();
        await Assert.That(plan!.CrossesSeam).IsEqualTo(afterSeamCount > 0);
        var stations = plan.Stations.ToArray();
        await Assert.That(stations.Length).IsEqualTo(order.Length);
        for (var i = 0; i < order.Length; i++)
        {
            await Assert.That(stations[i].EndIndex).IsEqualTo(order[i]);
            await Assert.That(stations[i].GuideParameter).IsEqualTo(expected[order[i]]).Within(1e-9);
            await Assert.That(stations[i].IsPastSeam).IsEqualTo(i >= order.Length - afterSeamCount);
        }
    }
}
