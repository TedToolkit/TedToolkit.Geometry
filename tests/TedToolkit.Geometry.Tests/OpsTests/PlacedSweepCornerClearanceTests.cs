using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class PlacedSweepCornerClearanceTests
{
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Closed_follow_refuses_the_first_corner_whose_center_is_proved_past(bool cap)
    {
        // Source: a_section_reaching_past_a_closed_paths_corner_centres_is_refused.
        await CheckRefusal(Across(-10, 2.1), RoundedRectangle(), cap, 1, 2.1, 2);
    }

    [Test]
    public async Task Open_follow_measures_reach_after_carrying_the_section_around_the_earlier_corner()
    {
        // Source: a_section_carried_round_one_corner_is_refused_at_a_tighter_one.
        SweepCurveRange[] path =
        [
            Line(new(0, -10, 0), new(10, -10, 0)),
            Arc(new(10, -7, 0), new(0, -1, 0), 3),
            Line(new(13, -7, 0), new(13, 5, 0)),
            Arc(new(11.5, 5, 0), new(1, 0, 0), 1.5),
            Line(new(11.5, 6.5, 0), new(0, 6.5, 0))
        ];
        await CheckRefusal(Across(-10, 2), path, true, 3, 2, 1.5);
    }

    [Test]
    [Arguments(1.9)]
    [Arguments(1.999999)]
    [Arguments(2.0)]
    [Arguments(2.000001)]
    public async Task Closed_follow_accepts_sections_inside_or_within_the_corner_band(double width)
    {
        // Source: a_closed_sweep_whose_inner_edge_lies_on_the_corner_centres_is_a_solid
        // and a_pipe_and_a_stepped_section_are_refused_with_their_furthest_reach.
        var result = BrepOperations.SweepPlaced(Across(-10, width), RoundedRectangle(), SweepTransport.Follow);
        if (width == 1.999999)
            await Assert.That(result.Route).IsEqualTo(SweepRoute.Segmented);
        var volume = BrepOperations.Measure(result.Body, 1e-8).Volume;
        await Assert.That(volume).IsEqualTo(2 * width * (104 + 4 * Math.PI)).Within(1e-7);
    }

    [Test]
    public async Task A_common_axis_revolution_does_not_use_the_corner_refusal()
    {
        // Source: a_pipe_and_a_stepped_section_are_refused_with_their_furthest_reach.
        // This section is entirely on the far side of the common axis.
        var center = new Coordinate3(0, -8, 0);
        SweepCurveRange[] path =
        [
            Arc(center, new(0, -1, 0), 2, Math.PI),
            Arc(center, new(0, 1, 0), 2, Math.PI)
        ];
        var result = BrepOperations.SweepPlaced(Across(-6.5, .3), path, SweepTransport.Follow);
        await Assert.That(result.Route).IsEqualTo(SweepRoute.Circular);
        var volume = BrepOperations.Measure(result.Body, 1e-8).Volume;
        await Assert.That(volume).IsEqualTo(.6 * 1.5 * Math.Tau).Within(1e-8);
    }

    private static async Task CheckRefusal(CurveRecord[] profile, SweepCurveRange[] path, bool cap,
        int piece, double reach, double radius)
    {
        Action sweep = () => BrepOperations.SweepPlaced(profile, path, SweepTransport.Follow, cap);
        var refusal = await Assert.That(sweep).Throws<SweepSectionPastCornerException>();
        await Assert.That(refusal!.PieceIndex).IsEqualTo(piece);
        await Assert.That(refusal.Reach).IsEqualTo(reach).Within(1e-11);
        await Assert.That(refusal.Radius).IsEqualTo(radius).Within(1e-11);
    }

    private static CurveRecord[] Across(double y, double width)
    {
        Coordinate3 outer = new(0, y - width, 0);
        Coordinate3 inner = new(0, y + width, 0);
        var topInner = inner with { Z = 1 };
        var topOuter = outer with { Z = 1 };
        return
        [
            new SegmentRecord(outer, inner), new SegmentRecord(inner, topInner),
            new SegmentRecord(topInner, topOuter), new SegmentRecord(topOuter, outer)
        ];
    }

    private static SweepCurveRange[] RoundedRectangle() =>
    [
        Line(new(0, -10, 0), new(18, -10, 0)),
        Arc(new(18, -8, 0), new(0, -1, 0), 2),
        Line(new(20, -8, 0), new(20, 8, 0)),
        Arc(new(18, 8, 0), new(1, 0, 0), 2),
        Line(new(18, 10, 0), new(-18, 10, 0)),
        Arc(new(-18, 8, 0), new(0, 1, 0), 2),
        Line(new(-20, 8, 0), new(-20, -8, 0)),
        Arc(new(-18, -8, 0), new(-1, 0, 0), 2),
        Line(new(-18, -10, 0), new(0, -10, 0))
    ];

    private static SweepCurveRange Line(Coordinate3 start, Coordinate3 end) =>
        new(new SegmentRecord(start, end), 0, 1);

    private static SweepCurveRange Arc(Coordinate3 center, Coordinate3 radial, double radius, double end = Math.PI / 2) =>
        new(new CircleRecord(center, radial, new(-radial.Y, radial.X, 0), radius), 0, end);
}
