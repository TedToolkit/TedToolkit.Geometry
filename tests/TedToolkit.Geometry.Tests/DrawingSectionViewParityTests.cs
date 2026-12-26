// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts drawing/cutting_line_tests.rs, engine/src/{drawing_view,cmd/drawing_view_tests}.rs
// and feature-drawing/src/section_reach.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class DrawingSectionViewParityTests
{
    private static readonly Frame3d Front = FrontAt(default);

    // cutting_line_tests.rs::a_line_along_a_paper_axis_gives_the_parent_turned_about_it.
    [Test]
    public async Task Should_turn_the_view_about_its_first_leg_in_either_traversal_order()
    {
        var top = DrawingSectionView.Create(Front, [new(-10, 5), new(50, 5)], DrawingSectionSide.Right);
        var reversed = DrawingSectionView.Create(Front, [new(50, 5), new(-10, 5)], DrawingSectionSide.Left);
        var bottom = DrawingSectionView.Create(Front, [new(-10, 5), new(50, 5)], DrawingSectionSide.Left);
        var half = DrawingSectionView.Create(Front, [new(-10, 5), new(20, 5), new(20, 20)], DrawingSectionSide.Right);
        await Assert.That(top.Basis).IsEqualTo(Frame3d.Identity);
        await Assert.That(reversed.Basis).IsEqualTo(top.Basis);
        await Assert.That(half.Basis).IsEqualTo(top.Basis);
        await Assert.That(half.Arrows).IsEqualTo(new Vector2d(0, -1));
        await Assert.That(bottom.Basis.YAxis).IsEqualTo(new Vector3d(0, -1, 0));
        await Assert.That(half.Planes.Length).IsEqualTo(2);
        await Assert.That(half.Planes[0].ZAxis).IsEqualTo(new Vector3d(0, 0, -1));
        await Assert.That(half.Planes[1].ZAxis).IsEqualTo(new Vector3d(1, 0, 0));
        var front = DrawingSectionView.Create(top.Basis, [new(0, 5), new(40, 5)], DrawingSectionSide.Left);
        await Assert.That(front.Basis).IsEqualTo(Front);
    }

    [Test]
    [Arguments(DrawingSectionSide.Left)]
    [Arguments(DrawingSectionSide.Right)]
    public async Task Should_keep_a_slanted_line_in_the_view_and_face_against_the_arrows(DrawingSectionSide side)
    {
        var parent = FrontAt(new(3, -2, 7));
        var cut = DrawingSectionView.Create(parent, [new(1, 2), new(1 + Math.Sqrt(3) * 10, 12)], side);
        await Assert.That(cut.Basis.Origin).IsEqualTo(parent.Origin);
        await Assert.That(cut.Basis.IsValid()).IsTrue();
        await Assert.That(cut.Planes[0].Origin).IsEqualTo(new Point3d(4, -2, 9));
        await Assert.That(cut.Basis.ZAxis.Dot(cut.Planes[0].ZAxis)).IsLessThan(-1 + 1e-12);
        await Assert.That(Math.Abs(cut.Basis.ZAxis.Dot(cut.Planes[0].XAxis))).IsLessThan(1e-12);
    }

    // cutting_line_tests.rs::the_kept_region_holds_the_arrows_side.
    [Test]
    public async Task Should_keep_the_same_cells_of_the_forty_millimetre_box_as_the_authored_cuts()
    {
        await Check([new(-5, 20), new(45, 20)], DrawingSectionSide.Left, 800);
        await Check([new(-5, 20), new(45, 20)], DrawingSectionSide.Right, 800);
        await Check([new(10, 10), new(12, 10)], DrawingSectionSide.Right, 400);
        await Check([new(0, 0), new(40, 20)], DrawingSectionSide.Right, 400);
        await Check([new(-5, 20), new(20, 20), new(20, -5)], DrawingSectionSide.Left, 1200);
        await Check([new(-5, 20), new(20, 20), new(20, 45)], DrawingSectionSide.Right, 1200);
        await Check([new(-5, 60), new(45, 60)], DrawingSectionSide.Right, 1600);
        await Check([new(-5, 60), new(45, 60)], DrawingSectionSide.Left, 0);

        static async Task Check(Point2d[] points, DrawingSectionSide side, int expected)
        {
            var region = DrawingSectionView.Create(Front, points, side).GetKeptLoop(new(0, 0, 40, 40));
            await Assert.That(region.IsClosed(0)).IsTrue();
            await Assert.That(region.GetSignedArea().Value).IsGreaterThan(0);
            var cells = 0;
            for (var x = 0; x < 40; x++)
            for (var y = 0; y < 40; y++)
                if (region.Contains(new(x + .5, y + .5)) == true)
                    cells++;
            await Assert.That(cells).IsEqualTo(expected);
        }
    }

    // drawing_view.rs::a_half_section_keeps_three_quarters and cut_faces.
    [Test]
    public async Task Should_keep_three_quarters_of_the_block_and_hatch_only_the_visible_cut_leg()
    {
        var cut = DrawingSectionView.Create(Front, [new(-10, 10), new(20, 10), new(20, 30)], DrawingSectionSide.Right);
        var region = cut.GetKeptLoop(new(0, 0, 40, 20));
        var retained = 0;
        for (var x = 0; x < 40; x++)
        for (var z = 0; z < 20; z++)
            if (region.Contains(new(x + .5, z + .5)) == true)
                retained++;
        await Assert.That(retained * 20).IsEqualTo(12_000);
        var block = new Bounds3d(0, 0, 0, 40, 20, 20);
        var cap = Frame3d.Identity.Translate(new(0, 0, 10));
        await Assert.That(cut.IsCutFace(block, cap, 1e-6)).IsTrue();
        await Assert.That(cut.IsCutFace(block, cap.Translate(new(0, 0, 2e-6)), 1e-6)).IsFalse();
        await Assert.That(cut.IsCutFace(block, cut.Planes[0], 1e-6)).IsFalse();
        await Assert.That(cut.IsCutFace(block, cut.Planes[1], 1e-6)).IsFalse();
        await Assert.That(cut.IsCutFace(new(0, 0, 0, 40, 20, 10), cap, 1e-6)).IsFalse();
    }

    // Paper fixtures from engine/src/cmd/drawing_view_tests.rs at 1:2.
    [Test]
    public async Task Should_keep_the_five_millimetre_paper_gap_and_the_open_bore_clear()
    {
        var full = DrawingSectionView.Create(Front, [new(-10, 10), new(60, 10)], DrawingSectionSide.Left);
        var first = full.Hatch([Box(0, 0, 10, 10)]);
        var second = full.Hatch([Box(15, 0, 25, 10)]);
        await Assert.That(first.Filled || second.Filled).IsFalse();
        await Assert.That(first.Strokes.Length).IsGreaterThanOrEqualTo(3);
        await Assert.That(second.Strokes.Length).IsGreaterThanOrEqualTo(3);
        var right = first.Strokes.Max(mark => Math.Max(mark.Start.X, mark.End.X));
        var left = second.Strokes.Min(mark => Math.Min(mark.Start.X, mark.End.X));
        await Assert.That(left - right).IsEqualTo(5d).Within(1e-6);

        var walls = full.Hatch([Box(-10, -5, -2.5, 5), Box(2.5, -5, 10, 5)]);
        await Assert.That(walls.Strokes.Any(mark => mark.Start.X < 0)).IsTrue();
        await Assert.That(walls.Strokes.Any(mark => mark.Start.X > 0)).IsTrue();
        await Assert.That(walls.Strokes.All(mark => Math.Max(mark.Start.X, mark.End.X) <= -2.5 + 1e-6 ||
            Math.Min(mark.Start.X, mark.End.X) >= 2.5 - 1e-6)).IsTrue();
    }

    [Test]
    public async Task Should_fill_the_thin_plate_only_when_all_cut_faces_are_too_narrow()
    {
        var full = DrawingSectionView.Create(Front, [new(20, -10), new(20, 10)], DrawingSectionSide.Left);
        var plate = Box(0, 0, 20, .25);
        var filled = full.Hatch([plate]);
        await Assert.That(filled.Filled).IsTrue();
        await Assert.That(filled.Strokes.IsEmpty).IsTrue();
        var mixed = full.Hatch([plate, Box(25, 0, 45, 10)]);
        await Assert.That(mixed.Filled).IsFalse();
        await Assert.That(mixed.Strokes.IsEmpty).IsFalse();
        var equal = full.Hatch([Box(0, 0, 5, 2.5)]);
        await Assert.That(equal.Filled).IsFalse();
        var denser = full.Hatch([Box(0, 0, 5, 2)], colour: 1);
        await Assert.That(denser.Filled).IsFalse();
    }

    [Test]
    public async Task Should_share_a_vertex_clearing_phase_across_both_faces_of_a_half_cut()
    {
        var half = DrawingSectionView.Create(Front, [new(0, 0), new(5, 0), new(5, 4)], DrawingSectionSide.Right);
        var faces = new[] { Box(0, 0, 10, 10), Box(15, 0, 25, 10) };
        var hatch = half.Hatch(faces, turned: true);
        await Assert.That(hatch.Strokes.Length).IsGreaterThan(3);
        var points = faces.SelectMany(face => face.Outer).ToArray();
        foreach (var mark in hatch.Strokes)
        {
            await Assert.That(mark.Start.DistanceTo(mark.End)).IsGreaterThan(0);
            await Assert.That(mark.Start.X + mark.Start.Y).IsEqualTo(mark.End.X + mark.End.Y).Within(1e-10);
            await Assert.That(points.Any(p => p.DistanceTo(mark.Start) < 1e-6 || p.DistanceTo(mark.End) < 1e-6)).IsFalse();
        }
    }

    [Test]
    public async Task Should_refuse_invalid_corners_and_allow_the_exact_angular_and_length_limits()
    {
        await Assert.That(() => Cut([new(0, 0), new(1, 0), new(1, -1)])).Throws<ArgumentException>();
        await Assert.That(() => Cut([new(0, 0), new(1, 0), new(1.1, 1)])).Throws<ArgumentException>();
        await Assert.That(() => Cut([new(0, 0), new(9e-7, 0)])).Throws<ArgumentException>();
        await Assert.That(() => Cut([new(0, 0), new(double.NaN, 1)])).Throws<ArgumentException>();
        await Assert.That(() => Cut([new(0, 0), new(1e12 + 1, 1)])).Throws<ArgumentException>();
        await Assert.That(() => Cut([new(-1, 0), default, new(1.1e-9, 1)])).Throws<ArgumentException>();
        await Assert.That(Cut([new(-1, 0), default, new(1e-9, 1)]).IsHalf).IsTrue();
        var full = Cut([default, new(1e-6, 0)]);
        await Assert.That(full.IsHalf).IsFalse();
        await Assert.That(() => full.GetKeptLoop(Bounds2d.Empty)).Throws<ArgumentException>();
        await Assert.That(() => full.GetKeptLoop(new(0, 0, 1e13, 1))).Throws<ArgumentException>();
        await Assert.That(() => full.GetKeptLoop(new(0, 0, double.NaN, 1))).Throws<ArgumentException>();

        static DrawingSectionView Cut(Point2d[] points) => DrawingSectionView.Create(Front, points, DrawingSectionSide.Right);
    }

    private static Frame3d FrontAt(Point3d origin)
    {
        if (!Frame3d.TryCreate(origin, new(1, 0, 0), new(0, 0, 1), out var frame))
            throw new InvalidOperationException();
        return frame;
    }

    private static PolygonHatchRegion Box(double x, double y, double right, double top) =>
        new([new(x, y), new(right, y), new(right, top), new(x, top)]);
}
