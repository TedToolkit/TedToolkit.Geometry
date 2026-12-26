// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Ports the four authored witnesses from cad-geom/src/annotation.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class AnnotationLayoutParityTests
{
    private static AnnotationTextFrame Box(double width, double height) =>
        AnnotationTextFrame.Turned(0).Include(default).Include(new(width, height));

    [Test]
    public async Task Should_keep_margins_on_their_own_sides_when_text_is_mirrored()
    {
        var frame = Box(20, 10);
        var margins = new AnnotationMargins(4, 1, 2, 3);
        var start = frame.Anchor(margins, AnnotationAlignment.Start, AnnotationAlignment.Start);
        await Assert.That(start.Position).IsEqualTo(new Point2d(4, 1));
        await Assert.That(start.Width).IsEqualTo(14d);
        var mirrored = frame.Anchor(margins, AnnotationAlignment.Start, AnnotationAlignment.End, mirror: true);
        await Assert.That(mirrored.Position).IsEqualTo(new Point2d(18, 7));
        var middle = frame.Anchor(new(30, 0, 30, double.NaN), AnnotationAlignment.Middle, AnnotationAlignment.Middle);
        await Assert.That(middle.Position).IsEqualTo(new Point2d(10, 5));
        await Assert.That(middle.Width).IsEqualTo(0d);
        var excess = frame.Anchor(new(30, 0, 0, 0), AnnotationAlignment.Middle, AnnotationAlignment.Start);
        await Assert.That(excess.Position).IsEqualTo(new Point2d(10, 0));
    }

    [Test]
    public async Task Should_measure_a_turned_box_on_its_own_axes()
    {
        var frame = AnnotationTextFrame.Turned(90).Include(default).Include(new(5, 10));
        var anchor = frame.Anchor(default, AnnotationAlignment.Start, AnnotationAlignment.Start);
        await Assert.That(anchor.Position.DistanceTo(new(0, 10))).IsLessThan(1e-9);
        await Assert.That(Math.Abs(anchor.Width - 10)).IsLessThan(1e-9);
        var level = frame.OnAxesOf(AnnotationTextFrame.Turned(0));
        await Assert.That(level.Extent.Min.DistanceTo(default)).IsLessThan(1e-6);
        await Assert.That(level.Extent.Max.DistanceTo(new(5, 10))).IsLessThan(1e-6);
    }

    [Test]
    public async Task Should_respect_merged_cells_and_keep_header_strokes_inside_the_table()
    {
        var table = Box(20, 10);
        Bounds2d[] cells = [new(0, 0, 20, 5), new(0, 5, 10, 10), new(10, 5, 20, 10)];
        var lines = AnnotationLayout.TableLines(table, cells, new(Outline: .2, Rows: .1, Columns: .1));
        await Assert.That(lines.Length).IsEqualTo(3);
        await Assert.That(lines[0].Closed).IsTrue();
        await Assert.That(lines[0].Points.SequenceEqual(table.Corners())).IsTrue();
        await Assert.That(lines[0].Width).IsEqualTo(.2);
        await CheckLine(lines[1], new(0, 5), new(20, 5), .1);
        await CheckLine(lines[2], new(10, 5), new(10, 10), .1);

        var header = AnnotationLayout.TableLines(table, cells, new(Header: .3));
        await Assert.That(header.Length).IsEqualTo(1);
        await CheckLine(header[0], new(0, 5), new(20, 5), .3);

        Bounds2d[] tall = [new(0, 0, 10, 10), new(10, 0, 20, 5), new(10, 5, 20, 10), new(0, 10, 20, 15)];
        var shortHeader = AnnotationLayout.TableLines(Box(20, 15), tall, new(Header: .3));
        await Assert.That(shortHeader.Length).IsEqualTo(1);
        await CheckLine(shortHeader[0], new(10, 5), new(20, 5), .3);
    }

    [Test]
    public async Task Should_choose_the_text_side_and_point_the_aligned_arrows_outward()
    {
        var style = new AnnotationDimensionStyle(1, .5, 1);
        var lines = AnnotationLayout.DimensionLines(AnnotationDimensionKind.Aligned, default, new(10, 0),
            5, style, new(5, -6)).GetValueOrDefault();
        await Assert.That(lines.Length).IsEqualTo(7);
        await Assert.That(lines[0]).IsEqualTo(new PlanarSegment2d(new(0, -.5), new(0, -6)));
        await Assert.That(lines[2]).IsEqualTo(new PlanarSegment2d(new(0, -5), new(10, -5)));
        await Assert.That(lines[3].Start.X).IsGreaterThan(0);
        await Assert.That(AnnotationLayout.DimensionLines(AnnotationDimensionKind.Aligned, default, default, 1, style).HasValue)
            .IsFalse();
        var cross = AnnotationLayout.DimensionLines(AnnotationDimensionKind.Center, default, new(2, 0), style: style)
            .GetValueOrDefault();
        await Assert.That(cross.Length).IsEqualTo(2);
        await Assert.That(cross[0]).IsEqualTo(new PlanarSegment2d(new(-2, 0), new(2, 0)));
        await Assert.That(cross[1]).IsEqualTo(new PlanarSegment2d(new(0, -2), new(0, 2)));
    }

    [Test]
    public async Task Should_follow_the_signed_orthogonal_axis_and_clip_the_extension_gap()
    {
        var horizontal = AnnotationLayout.DimensionLines(AnnotationDimensionKind.Horizontal, new(8, 3), new(2, 4),
            2, new(1, 4, .5, true)).GetValueOrDefault();
        await Assert.That(horizontal.Length).IsEqualTo(7);
        await Assert.That(horizontal[0]).IsEqualTo(new PlanarSegment2d(new(8, 1), new(8, .5)));
        await Assert.That(horizontal[2]).IsEqualTo(new PlanarSegment2d(new(8, 1), new(2, 1)));
        await Assert.That(horizontal[3].Start.X).IsGreaterThan(8);

        var vertical = AnnotationLayout.DimensionLines(AnnotationDimensionKind.Vertical, new(8, 3), new(2, 4), 2)
            .GetValueOrDefault();
        await Assert.That(vertical.Length).IsEqualTo(3);
        await Assert.That(vertical[2]).IsEqualTo(new PlanarSegment2d(new(6, 3), new(6, 4)));
    }

    [Test]
    public async Task Should_keep_the_leader_and_radial_arrow_tips_and_filter_degenerate_strokes()
    {
        var style = new AnnotationDimensionStyle(ArrowLength: 2, Inward: true);
        var leader = AnnotationLayout.DimensionLines(AnnotationDimensionKind.Leader, default, new(3, 4), style: style)
            .GetValueOrDefault();
        await Assert.That(leader.Length).IsEqualTo(3);
        await Assert.That(leader[1].End).IsEqualTo(default(Point2d));
        var radial = AnnotationLayout.DimensionLines(AnnotationDimensionKind.Radial, default, new(3, 4), 5, style)
            .GetValueOrDefault();
        await Assert.That(radial.Length).IsEqualTo(3);
        await Assert.That(radial[0]).IsEqualTo(new PlanarSegment2d(new(3, 4), new(6, 8)));
        await Assert.That(radial[1].End).IsEqualTo(new Point2d(3, 4));
        await Assert.That(AnnotationLayout.DimensionLines(AnnotationDimensionKind.Radial, default, default).HasValue)
            .IsFalse();
        var empty = AnnotationLayout.DimensionLines(AnnotationDimensionKind.Leader, default, default);
        await Assert.That(empty.GetValueOrDefault().IsEmpty).IsTrue();
        var invalid = AnnotationLayout.DimensionLines(AnnotationDimensionKind.Center, default, new(double.NaN, 0));
        await Assert.That(invalid.GetValueOrDefault().IsEmpty).IsTrue();
    }

    private static async Task CheckLine(AnnotationLine line, Point2d start, Point2d end, double width)
    {
        await Assert.That(line.Closed).IsFalse();
        await Assert.That(line.Width).IsEqualTo(width);
        await Assert.That(line.Points.Length).IsEqualTo(2);
        await Assert.That(line.Points[0]).IsEqualTo(start);
        await Assert.That(line.Points[1]).IsEqualTo(end);
    }
}
