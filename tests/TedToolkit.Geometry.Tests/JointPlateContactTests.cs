// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays cad-geom/src/plate_layout_tests.rs::strip_distance_lines_and_point,
// boundary_runs_on_a_strip, overhang_pieces_of_a_strip, hole_runs_keep_clear_of_the_edge_and_the_other_strip
// and strip_contact_and_packer_pieces.

using static TedToolkit.Geometry.JointPlateLayout;

namespace TedToolkit.Geometry.Tests;

internal sealed class JointPlateContactTests
{
    private static readonly JointPlateStrip Horizontal = new(new(1, 0), 0, 10, null);
    private static readonly JointPlateStrip Vertical = new(new(0, 1), 0, 20, null);

    [Test]
    public async Task Should_measure_the_corner_of_a_branch_and_keep_a_through_member_open_in_both_directions()
    {
        var arm = Horizontal with { Start = 0 };
        await Assert.That(StripDistance(new(0, 20), arm)).IsEqualTo(15d);
        await Assert.That(StripDistance(new(-3, 9), arm)).IsEqualTo(5d);
        await Assert.That(StripDistance(new(5, 2), arm)).IsEqualTo(0d);
        await Assert.That(StripDistance(new(-30, 2), Horizontal)).IsEqualTo(0d);
        var planes = StripLines(arm);
        await Assert.That(planes.Length).IsEqualTo(3);
        await Assert.That(planes[0]).IsEqualTo((new Point2d(0, 5), new Vector2d(0, 1)));
        await Assert.That(planes[1]).IsEqualTo((new Point2d(0, -5), new Vector2d(0, -1)));
        await Assert.That(planes[2]).IsEqualTo((default(Point2d), new Vector2d(-1, 0)));
        await Assert.That(StripLines(Horizontal).Length).IsEqualTo(2);
        await Assert.That(StripPoint(Vertical with { Side = 2 }, 3, 1)).IsEqualTo(new Point2d(-3, 3));

        // As in the low-level plate helper, max(NaN, 0) takes the finite argument.
        var invalid = arm with { Direction = new(double.NaN, double.NaN) };
        await Assert.That(StripDistance(new(0, 20), invalid)).IsEqualTo(0d);
        await Assert.That(StripLines(invalid).All(line => !double.IsFinite(line.Point.X) &&
            !double.IsFinite(line.Normal.X))).IsTrue();
        await Assert.That(double.IsFinite(StripPoint(invalid, 1, 1).X)).IsFalse();
    }

    [Test]
    public async Task Should_split_the_boundary_in_place_and_give_overlap_to_the_first_member()
    {
        var square = Box(10);
        var runs = BoundaryRuns([Horizontal], square);
        await Assert.That(runs.Length).IsEqualTo(8);
        await Assert.That(runs.Where(r => r.Member == 0).Select(r => SegmentLength(r.Segment))
            .SequenceEqual([10d, 10d])).IsTrue();
        await Assert.That(runs.Sum(r => SegmentLength(r.Segment))).IsEqualTo(80d);
        await Assert.That(BoundaryRuns([Horizontal], new([])).Length).IsEqualTo(0);

        // The start line still cuts the horizontal pieces, including where
        // they are already covered by the earlier through strip.
        var projected = BoundaryRuns([Horizontal, Horizontal with { Start = 0 }], square);
        await Assert.That(projected.Length).IsEqualTo(10);
        await Assert.That(projected.All(r => r.Member != 1)).IsTrue();
        var disk = new PlanarProfileLoop([new ProfileArc(default, 10, 0, Math.Tau)]);
        var circular = BoundaryRuns([Horizontal], disk);
        await Assert.That(circular.Length).IsEqualTo(5);
        await Assert.That(circular.All(r => r.Segment is ProfileArc)).IsTrue();
        await Assert.That(circular.Count(r => r.Member == 0)).IsEqualTo(3);
        await Assert.That(circular.Sum(r => SegmentLength(r.Segment))).IsEqualTo(10 * Math.Tau).Within(1e-11);
    }

    [Test]
    public async Task Should_trace_exposed_sides_in_order_and_join_runs_outside_the_other_branch()
    {
        var square = Box(10);
        var both = OverhangPieces([Horizontal], [20], square, .5);
        await Assert.That(both.Length).IsEqualTo(2);
        for (var i = 0; i < both.Length; i++)
        {
            var (member, line, length) = both[i];
            await Assert.That(member).IsEqualTo(0);
            await Assert.That(length).IsEqualTo(20d).Within(1e-12);
            await Assert.That(line.Start.X).IsEqualTo(-10d).Within(1e-12);
            await Assert.That(line.End.X).IsEqualTo(10d).Within(1e-12);
            await Assert.That(line.Start.Y).IsEqualTo(i == 0 ? 5d : -5d);
        }
        await Assert.That(OverhangPieces([Horizontal], [], square, .5).Length).IsEqualTo(0);
        await Assert.That(OverhangPieces([Horizontal], [20], square, 5).Length).IsEqualTo(0);
        await Assert.That(OverhangPieces([Horizontal with { Start = 45 }], [20], square, .5).Length).IsEqualTo(0);
        var nan = Horizontal with { Direction = new(double.NaN, double.NaN) };
        await Assert.That(OverhangPieces([nan], [20], square, .5).Length).IsEqualTo(0);

        // Zip stops after one member. The second still obstructs the left run.
        // The cuts on the right are outside the branch and merge back together.
        var branch = Vertical with { Width = 4, Start = 0 };
        var cut = OverhangPieces([Horizontal, branch], [20], square, .5);
        await Assert.That(cut.Length).IsEqualTo(3);
        await Assert.That(cut.All(run => run.Member == 0)).IsTrue();
        await Assert.That(cut[0].Segment.End.X).IsEqualTo(-2d).Within(1e-12);
        await Assert.That(cut[1].Segment.Start.X).IsEqualTo(2d).Within(1e-12);
        await Assert.That(cut[2].Length).IsEqualTo(20d).Within(1e-12);
    }

    [Test]
    public async Task Should_cut_overhangs_at_vertices_even_when_no_segment_crosses_there()
    {
        var diamond = Polygon([new(-10, 0), new(0, -10), new(10, 0), new(5, 5), new(0, 10), new(-5, 5)]);
        var runs = OverhangPieces([Horizontal], [20], diamond, .1);
        await Assert.That(runs.Length).IsEqualTo(2);
        await Assert.That(runs[0].Segment.Start.X).IsEqualTo(-5d).Within(1e-12);
        await Assert.That(runs[0].Segment.End.X).IsEqualTo(5d).Within(1e-12);
        await Assert.That(runs[1].Length).IsEqualTo(10d).Within(1e-12);
    }

    [Test]
    public async Task Should_keep_every_allowed_grid_centre_in_inclusive_runs()
    {
        var boundary = Box(100);
        var runs = HoleRuns(Horizontal, 0, -100, .5, 401, boundary, 10, [Vertical], 10);
        await Assert.That(runs.SequenceEqual([(-90d, -20d), (20d, 90d)])).IsTrue();
        await Assert.That(HoleRuns(Horizontal, 0, -100, .5, 401, new([]), 10, [], 10).Length).IsEqualTo(0);
        await Assert.That(HoleRuns(Horizontal, 0, -100, .5, 0, boundary, 10, [], 10).Length).IsEqualTo(0);
        await Assert.That(HoleRuns(Horizontal, 0, -20, 20, 3, boundary, 10, [Vertical], 10)
            .SequenceEqual([(-20d, -20d), (20d, 20d)])).IsTrue();
        await Assert.That(HolePointValid(new(20 - .5e-9, 0), boundary, 10, [Vertical], 10)).IsTrue();
        await Assert.That(HolePointValid(new(20 - 2e-9, 0), boundary, 10, [Vertical], 10)).IsFalse();
        await Assert.That(HolePointValid(new(90 + .5e-9, 0), boundary, 10, [], 10)).IsTrue();
        await Assert.That(HolePointValid(new(90 + 2e-9, 0), boundary, 10, [], 10)).IsFalse();
    }

    [Test]
    public async Task Should_test_the_contact_polygon_while_measuring_clearance_to_the_authored_arc()
    {
        var disk = new PlanarProfileLoop([new ProfileArc(default, 10, 0, Math.Tau)]);
        await Assert.That(HolePointValid(default, disk, 10, [], 0)).IsTrue();
        // 223 chords leave the edge on the negative X ray at -10 cos(π/223).
        // The first point is inside the true circle but outside its containment polygon.
        await Assert.That(HolePointValid(new(-9.9995, 0), disk, .0001, [], 0)).IsFalse();
        await Assert.That(HolePointValid(new(-9.998, 0), disk, .001, [], 0)).IsTrue();
        await Assert.That(HolePointValid(new(-9.998, 0), disk, .0021, [], 0)).IsFalse();
    }

    [Test]
    public async Task Should_clip_the_contact_and_order_the_three_disjoint_packer_regions()
    {
        var box = Box(100);
        var own = Horizontal with { Width = 20 };
        var half = StripContact(box, own with { Start = 0 });
        await Assert.That(half.GetSignedArea().Value).IsEqualTo(2000d).Within(1e-9);
        var whole = PackerPieces(box, own, []);
        await Assert.That(whole.Length).IsEqualTo(1);
        await Assert.That(whole[0].GetSignedArea().Value).IsEqualTo(4000d).Within(1e-9);
        var pieces = PackerPieces(box, own, [Vertical]);
        await Assert.That(pieces.Length).IsEqualTo(2);
        await Assert.That(pieces[0].Contains(new(-50, 0)) == true).IsTrue();
        await Assert.That(pieces[1].Contains(new(50, 0)) == true).IsTrue();
        foreach (var piece in pieces)
            await Assert.That(piece.GetSignedArea().Value).IsEqualTo(1800d).Within(1e-9);
        var split = PackerPieces(box, own, [Vertical with { Start = 0 }]);
        await Assert.That(split.Length).IsEqualTo(3);
        await Assert.That(split[2].GetSignedArea().Value).IsEqualTo(200d).Within(1e-9);
        await Assert.That(split[2].Contains(new(0, -5)) == true).IsTrue();
        var slotted = PackerPieces(box, own, [Vertical with { Start = 0 }, Horizontal with { Width = 4 }]);
        await Assert.That(slotted.Length).IsEqualTo(5);
        await Assert.That(slotted.Select(piece => piece.GetSignedArea().Value).Sum()).IsEqualTo(3040d).Within(1e-9);
        await Assert.That(slotted[^1].GetSignedArea().Value).IsEqualTo(160d).Within(1e-9);
        await Assert.That(StripContact(new([]), own).Segments.IsEmpty).IsTrue();
        await Assert.That(PackerPieces(new([]), own, [Vertical]).Length).IsEqualTo(0);
    }

    private static PlanarProfileLoop Box(double halfSize) =>
        Polygon([new(-halfSize, -halfSize), new(halfSize, -halfSize), new(halfSize, halfSize), new(-halfSize, halfSize)]);

    private static PlanarProfileLoop Polygon(Point2d[] points) => new([.. points.Select((p, i) =>
        new ProfileLine(p, points[(i + 1) % points.Length]))]);
}
