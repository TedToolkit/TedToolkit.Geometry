// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays cad-geom/src/plate_layout_tests.rs::seg_distance_to_lines_and_arcs,
// seg_length_tangent_and_piece, line_crossings_of_lines_and_arcs, seg_cuts_drop_tiny_pieces,
// clip_half_plane_of_a_square and cut_corners_of_a_square.

using static TedToolkit.Geometry.JointPlateLayout;

namespace TedToolkit.Geometry.Tests;

internal sealed class JointPlateBoundaryTests
{
    private static readonly JointPlateCornerCut Cut = new(1, 170 * Math.PI / 180, .45);

    [Test]
    public async Task Should_distance_to_the_bounded_arc_or_chord_including_point_segments()
    {
        var quarter = new ProfileArc(default, 10, 0, Math.PI / 2);
        await Assert.That(SegmentDistance(quarter, new(20, 0))).IsEqualTo(10d);
        await Assert.That(SegmentDistance(quarter, new(0, -5))).IsEqualTo(Math.Sqrt(125));
        await Assert.That(SegmentDistance(quarter, default)).IsEqualTo(10d);
        await Assert.That(SegmentDistance(quarter with { Radius = 0 }, new(3, 4))).IsEqualTo(5d);
        var clockwise = quarter with { StartAngleRadians = Math.PI / 4, SweepRadians = -Math.PI / 2 };
        await Assert.That(SegmentDistance(clockwise, new(7, 0))).IsEqualTo(3d);
        await Assert.That(SegmentDistance(clockwise, new(0, 10))).IsEqualTo(20 * Math.Sin(Math.PI / 8)).Within(1e-12);

        var line = new ProfileLine(default, new(10, 0));
        await Assert.That(SegmentDistance(line, new(5, 3))).IsEqualTo(3d);
        await Assert.That(SegmentDistance(line, new(13, 4))).IsEqualTo(5d);
        await Assert.That(SegmentDistance(new ProfileLine(new(1, 1), new(1, 1)), new(4, 5))).IsEqualTo(5d);
        var bezier = new ProfileBezier([new(0, 0), new(1, 1), new(2, 1), new(3, 0)]);
        await Assert.That(SegmentDistance(bezier, new(1, 2))).IsEqualTo(2d);
    }

    [Test]
    public async Task Should_keep_the_authored_endpoints_and_signed_angular_clock_when_cutting_a_segment()
    {
        var leg = new ProfileLine(default, new(3, 4));
        await Assert.That(SegmentLength(leg)).IsEqualTo(5d);
        await Assert.That(SegmentTangent(leg, .5)).IsEqualTo(new Vector2d(.6, .8));
        var ten = new ProfileLine(default, new(10, 0));
        await Assert.That(SegmentPiece(ten, .25, .5)).IsEqualTo(new ProfileLine(new(2.5, 0), new(5, 0)));
        await Assert.That(SegmentPiece(ten, 0, 1)).IsEqualTo(ten);
        var remote = new ProfileLine(new(-1e16, 0), new(1, 0));
        await Assert.That(SegmentPiece(remote, .5, 1).End).IsEqualTo(remote.End);
        var point = new ProfileLine(new(1, 1), new(1, 1));
        await Assert.That(double.IsFinite(SegmentTangent(point, .5).X)).IsFalse();

        var quarter = new ProfileArc(default, 10, 0, Math.PI / 2);
        var reverse = quarter with { SweepRadians = -Math.PI / 2 };
        await Assert.That(SegmentLength(reverse)).IsEqualTo(5 * Math.PI);
        await Assert.That((SegmentTangent(quarter, 0) - new Vector2d(0, 1)).Length).IsLessThan(1e-15);
        await Assert.That((SegmentTangent(reverse, 0) - new Vector2d(0, -1)).Length).IsLessThan(1e-15);
        await Assert.That(SegmentPiece(quarter, .5, 1)).IsEqualTo(new ProfileArc(default, 10, Math.PI / 4, Math.PI / 4));
        var zero = quarter with { Radius = 0 };
        await Assert.That(SegmentLength(zero)).IsEqualTo(0d);
        var invalid = (ProfileArc)SegmentPiece(zero, double.NaN, .5);
        await Assert.That(double.IsNaN(invalid.StartAngleRadians) && double.IsNaN(invalid.SweepRadians)).IsTrue();
        var cubic = new ProfileBezier([new(0, 0), new(1, 1), new(2, 1), new(3, 0)]);
        await Assert.That(SegmentPiece(cubic, .25, .5)).IsEqualTo(cubic);
    }

    [Test]
    public async Task Should_take_sorted_strict_crossings_without_endpoints_or_tangencies()
    {
        var ten = new ProfileLine(default, new(10, 0));
        var x = new Vector2d(1, 0);
        var y = new Vector2d(0, 1);
        var line = LineCrossings(ten, new(4, 0), x);
        await Assert.That(line.Length).IsEqualTo(1);
        await Assert.That(line[0]).IsEqualTo(.4);
        await Assert.That(LineCrossings(ten, new(10, 0), x).Length).IsEqualTo(0);
        await Assert.That(LineCrossings(ten, new(DistanceEpsilon, 0), x).Length).IsEqualTo(0);
        await Assert.That(LineCrossings(ten, new(4, 0), new(double.NaN, 1)).Length).IsEqualTo(0);
        var circle = new ProfileArc(default, 10, 0, Math.Tau);
        var hits = LineCrossings(circle, new(0, 5), y);
        await Assert.That(hits.Length).IsEqualTo(2);
        await Assert.That(hits[0]).IsEqualTo(1d / 12).Within(1e-12);
        await Assert.That(hits[1]).IsEqualTo(5d / 12).Within(1e-12);
        var backward = LineCrossings(circle with { SweepRadians = -Math.Tau }, new(0, 5), y);
        await Assert.That(backward[0]).IsEqualTo(7d / 12).Within(1e-12);
        await Assert.That(backward[1]).IsEqualTo(11d / 12).Within(1e-12);
        await Assert.That(LineCrossings(circle, new(0, 10), y).Length).IsEqualTo(0);
        await Assert.That(LineCrossings(circle, new(0, 20), y).Length).IsEqualTo(0);
        await Assert.That(LineCrossings(circle with { Radius = 0 }, default, y).Length).IsEqualTo(0);

        var sorted = SegmentCuts(ten, [.5, .2]);
        await Assert.That(sorted.SequenceEqual([(0d, .2), (.2, .5), (.5, 1d)])).IsTrue();
        var duplicate = SegmentCuts(ten, [.5, .5]);
        await Assert.That(duplicate.SequenceEqual([(0d, .5), (.5, 1d)])).IsTrue();
        await Assert.That(SegmentCuts(new ProfileLine(default, default), [.5]).Length).IsEqualTo(0);
        await Assert.That(SegmentCuts(new ProfileLine(default, new(DistanceEpsilon, 0)), []).Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_keep_the_nonpositive_side_and_close_each_gap_in_traversal_order()
    {
        var box = Square();
        var half = ClipHalfPlane(box, new(5, 0), new(2, 0));
        await Assert.That(half.IsClosed(1e-9)).IsTrue();
        await Assert.That(half.GetSignedArea().Value).IsEqualTo(50d).Within(1e-12);
        await Assert.That(ClipHalfPlane(box, new(-1, 0), new(1, 0)).Segments.IsEmpty).IsTrue();
        await Assert.That(ClipHalfPlane(new([]), new(5, 0), new(1, 0)).Segments.IsEmpty).IsTrue();
        foreach (var normal in new Vector2d[] { default, new(double.NaN, 1) })
            await Assert.That(ClipHalfPlane(box, new(5, 0), normal).Segments.SequenceEqual(box.Segments)).IsTrue();

        // A translated outline at the left edge is tested about its first
        // point. The same cut in world coordinates loses its area to rounding.
        const double offset = 1e12;
        var far = ClipHalfPlane(Square(offset), new(offset + 5, 0), new(1, 0));
        await Assert.That(far.Segments.Length).IsEqualTo(4);
        await Assert.That(PlateSignedArea(far)).IsEqualTo(50d);
        await Assert.That(ClipHalfPlane(box, new(DistanceEpsilon, 0), new(1, 0)).Segments.IsEmpty).IsTrue();

        PlanarProfileLoop fork = Polygon([new(0, 0), new(6, 0), new(6, 5), new(4, 5),
            new(4, 1), new(2, 1), new(2, 5), new(0, 5)]);
        var lobes = ClipHalfPlane(fork, new(0, 2), new(0, -1));
        await Assert.That(lobes.IsClosed(1e-9)).IsTrue();
        await Assert.That(lobes.GetSignedArea().Value).IsEqualTo(12d).Within(1e-12);
    }

    [Test]
    [Arguments(1)]
    [Arguments(-1)]
    public async Task Should_keep_the_exact_arc_and_bridge_its_ends_on_the_cutting_line(int direction)
    {
        var disk = new PlanarProfileLoop([new ProfileArc(default, 10, 0, direction * Math.Tau)]);
        var lower = ClipHalfPlane(disk, new(0, 5), new(0, 7));
        var arc = lower.Segments.OfType<ProfileArc>().Single(a => Math.Abs(a.SweepRadians) > Math.PI);
        await Assert.That(arc.SweepRadians).IsEqualTo(direction * 7 * Math.PI / 6).Within(1e-12);
        await Assert.That(lower.Segments.OfType<ProfileLine>().Count()).IsEqualTo(1);
        await Assert.That(lower.IsClosed(1e-9)).IsTrue();
        await Assert.That(lower.GetSignedArea().Value).IsEqualTo(direction * (200 * Math.PI / 3 + 25 * Math.Sqrt(3))).Within(1e-10);
        var contact = ClipHalfPlane(disk, new(0, -10), new(0, 1));
        await Assert.That(contact.Segments.IsEmpty).IsTrue();
    }

    [Test]
    public async Task Should_walk_between_cuttable_corners_across_the_perimeter_wrap()
    {
        var (cut, limited) = CutCorners(Square(), Cut);
        await Assert.That(limited).IsFalse();
        await Assert.That(cut.Segments.Length).IsEqualTo(8);
        await Assert.That(cut.GetSignedArea().Value).IsEqualTo(96d).Within(1e-9);
        var (shortened, clamped) = CutCorners(Square(), Cut with { Cutback = 100 });
        await Assert.That(clamped).IsTrue();
        await Assert.That(shortened.GetSignedArea().Value).IsEqualTo(59.5).Within(1e-9);
        await Assert.That(CutCorners(new([]), Cut).Boundary.Segments.IsEmpty).IsTrue();
        await Assert.That(CutCorners(new([]), Cut).Limited).IsFalse();
        await Assert.That(CutCorners(Square(), Cut with { MaximumAngle = 1 }).Boundary.Segments.Length).IsEqualTo(4);

        var sector = new PlanarProfileLoop([new ProfileArc(default, 10, 0, Math.PI / 2),
            new ProfileLine(new(0, 10), default), new ProfileLine(default, new(10, 0))]);
        var rounded = CutCorners(sector, Cut).Boundary;
        var shortenedArc = rounded.Segments.OfType<ProfileArc>().Single();
        await Assert.That(rounded.IsClosed(1e-9)).IsTrue();
        await Assert.That(shortenedArc.StartAngleRadians).IsEqualTo(Math.Sqrt(2) / 10).Within(1e-12);
        await Assert.That(shortenedArc.SweepRadians).IsEqualTo(Math.PI / 2 - Math.Sqrt(2) / 5).Within(1e-12);
    }

    private static PlanarProfileLoop Square(double lo = 0) =>
        Polygon([new(lo, lo), new(lo + 10, lo), new(lo + 10, lo + 10), new(lo, lo + 10)]);

    private static PlanarProfileLoop Polygon(Point2d[] corners) => new([.. corners.Select((p, i) =>
        new ProfileLine(p, corners[(i + 1) % corners.Length]))]);
}
