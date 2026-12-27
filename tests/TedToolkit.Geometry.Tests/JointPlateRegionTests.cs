// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Public layout replays from feature-frames/src/joint_plate_tests.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class JointPlateRegionTests
{
    private static JointPlateMember[] Tee(double reach) =>
    [
        new(new(1, 0), 0, 100, 80, true, -500, 500, reach, 0, -100),
        new(new(0, 1), 0, 100, 80, false, 0, 500, reach, 0, -100),
    ];

    private static PlanarProfileLoop Polygon(params Point2d[] points)
    {
        var lines = new PlanarProfileSegment[points.Length];
        for (var i = 0; i < points.Length; i++)
            lines[i] = new ProfileLine(points[i], points[(i + 1) % points.Length]);
        return new([.. lines]);
    }

    private static JointPlateHole Bore(double x, double y) => new(new(x, y), 0, x, y);

    [Test]
    public async Task Should_attribute_each_part_of_a_closed_run_to_its_first_support()
    {
        var members = Tee(100);
        var triangle = JointPlateLayout.CreateOutline(members).Boundary;
        var edges = JointPlateLayout.GetEdgeRuns(members, triangle);
        var r = Math.Sqrt(32500);
        await Assert.That(edges.Runs.Length).IsEqualTo(1);
        var run = edges.Runs[0];
        await Assert.That(run.Closed).IsTrue();
        await Assert.That(new PlanarProfileLoop(run.Segments).IsClosed(1e-9)).IsTrue();
        await Assert.That(Math.Abs(run.Length - (200 + 2 * r))).IsLessThan(1e-3);
        await Assert.That(Math.Abs(edges.PerMember[0] - (200 + 4d / 3 * r))).IsLessThan(1e-3);
        await Assert.That(Math.Abs(edges.PerMember[1] - 2d / 3 * r)).IsLessThan(1e-3);
        await Assert.That(Math.Abs(JointPlateLayout.GetContactArea(members, 0, triangle) - 13333.3333)).IsLessThan(1e-3);
        await Assert.That(Math.Abs(JointPlateLayout.GetContactArea(members, 1, triangle) - 6250)).IsLessThan(1e-3);
        await Assert.That(() => JointPlateLayout.GetContactArea(members, 2, triangle)).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_join_an_open_run_across_the_authored_start_of_the_boundary()
    {
        var members = Tee(260);
        members[0] = members[0] with { Through = false, Start = -50 };
        members[1] = members[1] with { Start = -50 };
        var plate = JointPlateLayout.CreateOutline(members);
        var edges = JointPlateLayout.GetEdgeRuns(members, plate.Boundary);
        var diagonal = 100 * Math.Sqrt(2);
        await Assert.That(edges.Runs.Length).IsEqualTo(1);
        await Assert.That(edges.Runs[0].Closed).IsFalse();
        await Assert.That(Math.Abs(edges.Runs[0].Length - (620 + 2 * diagonal))).IsLessThan(1e-3);
        await Assert.That(Math.Abs(edges.PerMember[0] - (410 + diagonal))).IsLessThan(1e-3);
        await Assert.That(Math.Abs(edges.PerMember[1] - (210 + diagonal))).IsLessThan(1e-3);
    }

    [Test]
    public async Task Should_use_the_true_arc_area_on_a_cross()
    {
        var members = Tee(260);
        members[1] = members[1] with { Through = true };
        var plate = JointPlateLayout.CreateOutline(members, arc: true);
        var expected = 2 * (50 * Math.Sqrt(260 * 260 - 2500) + 260 * 260 * Math.Asin(50d / 260));
        await Assert.That(plate.ArcRefused).IsFalse();
        foreach (var index in new[] { 0, 1 })
        {
            var actual = JointPlateLayout.GetContactArea(members, index, plate.Boundary);
            await Assert.That(Math.Abs(actual / expected - 1)).IsLessThan(1e-6);
        }
    }

    [Test]
    public async Task Should_exclude_the_chord_bottom_that_lies_on_the_plate_edge()
    {
        var members = Tee(260);
        var boundary = JointPlateLayout.CreateOutline(members).Boundary;
        var runs = JointPlateLayout.GetOverhangRuns(members, boundary);
        await Assert.That(runs.Length).IsEqualTo(4);
        for (var i = 0; i < runs.Length; i++)
        {
            var run = runs[i];
            var expected = i < 2 ? 260d * 210 / 310 - 50 : 260d - 310d * 50 / 260 - 50;
            await Assert.That(run.Member).IsEqualTo(i / 2);
            await Assert.That(Math.Abs(run.Length - expected)).IsLessThan(1e-3);
            await Assert.That(Math.Abs(run.Segment.Start.DistanceTo(run.Segment.End) - expected)).IsLessThan(1e-3);
            if (i < 2)
            {
                await Assert.That(Math.Abs(run.Segment.Start.Y - 50)).IsLessThan(1e-9);
                await Assert.That(Math.Abs(run.Segment.End.Y - 50)).IsLessThan(1e-9);
            }
        }
    }

    [Test]
    public async Task Should_give_equal_gaps_to_the_earlier_member_and_subtract_a_closer_branch()
    {
        var members = Tee(260);
        var boundary = JointPlateLayout.CreateOutline(members).Boundary;
        var band = JointPlateLayout.GetContactArea(members, 0, boundary);
        var chord = JointPlateLayout.GetPackerRegion(members, 0, [10, 10], boundary);
        var branch = JointPlateLayout.GetPackerRegion(members, 1, [10, 10], boundary);
        await Assert.That(chord.Length).IsEqualTo(1);
        await Assert.That(Math.Abs(chord[0].GetSignedArea().Value - band)).IsLessThan(1e-3);
        await Assert.That(branch.Length).IsEqualTo(1);
        await Assert.That(Math.Abs(branch[0].GetSignedArea().Value - 18019.23)).IsLessThan(.01);
        foreach (var edge in branch[0].Segments)
            await Assert.That(edge.Start.Y).IsGreaterThan(50 - 1e-9);
        var pieces = JointPlateLayout.GetPackerRegion(members, 0, [10, 0], boundary);
        await Assert.That(pieces.Length).IsEqualTo(3);
        await Assert.That(Math.Abs(pieces.Sum(s => s.GetSignedArea().Value) - (band - 5000))).IsLessThan(1e-3);
        await Assert.That(Math.Abs(pieces[2].GetSignedArea().Value - 5000)).IsLessThan(1e-3);
        await Assert.That(JointPlateLayout.GetPackerRegion(members, 1, [0, Math.BitDecrement(.5)], boundary).Length).IsEqualTo(0);
        await Assert.That(JointPlateLayout.GetPackerRegion(members, 1, [0, .5], boundary).Length).IsEqualTo(1);
        await Assert.That(() => JointPlateLayout.GetPackerRegion(members, 1, [0, double.NaN], boundary)).Throws<ArgumentException>();
        await Assert.That(() => JointPlateLayout.GetPackerRegion(members, 1, [10], boundary)).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_stop_packers_at_body_ends_and_refuse_two_lobes()
    {
        var strip = Polygon(new(-300, -50), new(300, -50), new(300, 50), new(-300, 50));
        var chord = Tee(260)[0] with { Start = -120, End = 170 };
        var branch = chord with { Through = false, Start = 50 };
        var band = JointPlateLayout.TrimPacker(strip, chord);
        var piece = JointPlateLayout.TrimPacker(strip, branch);
        await Assert.That(Math.Abs(band!.GetSignedArea().Value - 29000)).IsLessThan(1e-6);
        await Assert.That(Math.Abs(piece!.GetSignedArea().Value - 47000)).IsLessThan(1e-6);
        await Assert.That(JointPlateLayout.TrimPacker(strip, chord with { Start = 400, End = 500 })).IsNull();
        var unknown = JointPlateMember.Unmeasured(new(1, 0), 0, 100, 80, true, 0, 260);
        await Assert.That(() => JointPlateLayout.TrimPacker(strip, unknown)).Throws<ArgumentException>();
        var lobes = Polygon(new(0, 0), new(-100, 50), new(-100, -50), new(0, 0), new(100, -50), new(100, 50));
        await Assert.That(() => JointPlateLayout.TrimPacker(lobes, chord)).Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_keep_each_clockwise_bore_in_authored_order()
    {
        var triangle = JointPlateLayout.CreateOutline(Tee(260)).Boundary;
        var region = JointPlateLayout.CreatePlateRegion(triangle, [Bore(-75, 0), Bore(80, 0)], 22);
        await Assert.That(region.Outer).IsEqualTo(triangle);
        await Assert.That(region.Holes.Length).IsEqualTo(2);
        await Assert.That(region.Holes[0].Segments.Length).IsEqualTo(1);
        await Assert.That(region.Holes[0].Segments[0]).IsEqualTo(new ProfileArc(new(-75, 0), 11, 0, -Math.Tau));
        await Assert.That(region.Holes[1].Segments[0]).IsEqualTo(new ProfileArc(new(80, 0), 11, 0, -Math.Tau));
        await Assert.That(Math.Abs(region.GetSignedArea().Value - (80600 - 2 * Math.PI * 121))).IsLessThan(1e-5);
    }

    [Test]
    public async Task Should_refuse_touching_circles_and_keep_strict_clearance_at_both_limits()
    {
        var outline = JointPlateLayout.CreateOutline(Tee(260)).Boundary;
        PlanarProfileRegion Drill(double x, double y) =>
            JointPlateLayout.CreatePlateRegion(outline, [Bore(0, 0), Bore(x, y)], 22);
        await Assert.That(() => Drill(0, -39)).Throws<ArgumentException>();
        await Assert.That(() => Drill(0, -100)).Throws<ArgumentException>();
        await Assert.That(() => Drill(0, -39 + .5e-6)).Throws<ArgumentException>();
        await Assert.That(Drill(0, -39 + 2e-6).Holes.Length).IsEqualTo(2);
        await Assert.That(() => Drill(22 + 1e-6, 0)).Throws<ArgumentException>();
        await Assert.That(Drill(Math.BitIncrement(22 + 1e-6), 0).Holes.Length).IsEqualTo(2);
        await Assert.That(() => JointPlateLayout.CreatePlateRegion(outline.Reverse(), [], 22)).Throws<ArgumentException>();
        await Assert.That(() => JointPlateLayout.CreateHoleLoops([Bore(0, -1e7)], 22)).Throws<ArgumentException>();
        await Assert.That(() => JointPlateLayout.CreateHoleLoops([Bore(double.NaN, 0)], 22)).Throws<ArgumentException>();
        await Assert.That(() => JointPlateLayout.CreateHoleLoops([], double.NaN)).Throws<ArgumentOutOfRangeException>();
        const double c = 1e308;
        var overflow = Polygon(new(-c, -c), new(c, -c), new(c, c), new(-c, c));
        await Assert.That(() => JointPlateLayout.CreatePlateRegion(overflow, [], 22)).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_check_the_feature_limits_before_the_kernel()
    {
        var members = Tee(260);
        var outline = JointPlateLayout.CreateOutline(members);
        var tiny = JointPlateLayout.CreateOutline(members, cutback: Math.BitDecrement(1e-6));
        await Assert.That(tiny.Boundary.Segments.Length).IsEqualTo(outline.Boundary.Segments.Length);
        await Assert.That(() => JointPlateLayout.CreateOutline(members, setback: 50)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => JointPlateLayout.CreateOutline(members, cutback: double.PositiveInfinity)).Throws<ArgumentException>();
        await Assert.That(() => JointPlateLayout.CreateOutline([members[0], members[1] with { Width = 0 }])).Throws<ArgumentException>();
        await Assert.That(() => JointPlateLayout.CreateOutline([members[0], members[1] with { Reach = 1501 }])).Throws<ArgumentException>();
        await Assert.That(() => JointPlateLayout.CreateOutline([members[0], members[1] with { Direction = new(.8, .8) }])).Throws<ArgumentException>();
        await Assert.That(() => JointPlateLayout.CreateOutline([members[0], members[1] with { Direction = new(1, 0) }])).Throws<ArgumentException>();
        await Assert.That(() => JointPlateLayout.CreateOutline([members[0] with { Side = 151 }, members[1] with { Reach = 100 }])).Throws<ArgumentException>();
        var invalid = members[0] with { End = double.NaN };
        await Assert.That(() => JointPlateLayout.CreateOutline([invalid, members[1]])).Throws<ArgumentException>();
        invalid = members[0] with { Start = 100, End = 99 };
        await Assert.That(() => JointPlateLayout.CreateOutline([invalid, members[1]])).Throws<ArgumentException>();
        var arc = new PlanarProfileLoop([new ProfileArc(default, 5, 0, Math.Tau * 2)]);
        await Assert.That(() => JointPlateLayout.GetEdgeRuns(members, arc)).Throws<ArgumentException>();
        await Assert.That(() => JointPlateLayout.ClipPlate(arc, default, default)).Throws<ArgumentException>();
    }
}
