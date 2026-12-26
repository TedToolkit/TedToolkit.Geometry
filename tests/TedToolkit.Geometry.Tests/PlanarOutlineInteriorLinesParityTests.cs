// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore authors
// SPDX-License-Identifier: Apache-2.0
// Replays eval/outline/pieces.rs::a_line_across_the_inside_of_two_pieces_is_named.

namespace TedToolkit.Geometry.Tests;

internal sealed class PlanarOutlineInteriorLinesParityTests
{
    [Test]
    public async Task Should_name_the_crossbar_only_with_two_distinct_interior_hits()
    {
        PlanarCurvePiece[] pieces = [Line(0, 0, 10, 0), Line(0, 5, 10, 5), Line(2, 0, 2, 5)];
        var interior = PlanarOutline.GetInteriorLineIndices(pieces, 1e-6);
        await Assert.That(interior.SequenceEqual([2])).IsTrue();
        await Assert.That(PlanarOutline.GetInteriorLineIndices(pieces[..2], 1e-6).IsEmpty).IsTrue();
        await Assert.That(PlanarOutline.GetInteriorLineIndices(pieces, double.NaN).IsEmpty).IsTrue();
        await Assert.That(PlanarOutline.GetInteriorLineIndices(pieces, -1).IsEmpty).IsTrue();
        pieces[2] = Line(0, 0, 0, 5);
        await Assert.That(PlanarOutline.GetInteriorLineIndices(pieces, 1e-6).IsEmpty).IsTrue();
        pieces[2] = Line(2, 0, 2, 1);
        await Assert.That(PlanarOutline.GetInteriorLineIndices(pieces, 1e-6).IsEmpty).IsTrue();
        pieces[2] = Line(2, 0, 7, 0);
        await Assert.That(PlanarOutline.GetInteriorLineIndices(pieces, 1e-6).IsEmpty).IsTrue();
    }

    [Test]
    public async Task Should_distinguish_the_inclusive_distance_from_the_strict_endpoint_exclusion()
    {
        PlanarCurvePiece[] pieces = [Line(0, 0, 10, 0), Line(0, 5, 10, 5),
            Line(.25, 0, .25, 5), Line(3, .25, 3, 4.75), Line(8, 5, 8, 0)];
        await Assert.That(PlanarOutline.GetInteriorLineIndices(pieces, .25).SequenceEqual([3, 4])).IsTrue();
        await Assert.That(PlanarOutline.GetInteriorLineIndices(pieces, Math.BitDecrement(.25)).SequenceEqual([2, 4])).IsTrue();
        await Assert.That(PlanarOutline.GetInteriorLineIndices(pieces, 0).SequenceEqual([2, 4])).IsTrue();
    }

    [Test]
    public async Task Should_require_one_complete_arc_host_at_either_end_and_skip_closed_hosts()
    {
        PlanarCurvePiece[] pieces = [new PlanarCurvePiece.Arc(default, new(1, 0), new(-1, 0)),
            Line(-1, 4, 1, 4), Line(0, 1, 0, 4)];
        await Assert.That(PlanarOutline.GetInteriorLineIndices(pieces, 1e-6).SequenceEqual([2])).IsTrue();
        pieces[0] = new PlanarCurvePiece.Circle(default, 1);
        await Assert.That(PlanarOutline.GetInteriorLineIndices(pieces, 1e-6).IsEmpty).IsTrue();
        pieces[0] = new PlanarCurvePiece.Spline(1, [0, 0, 1, 1], [new(-1, 1), new(1, 1)], []);
        await Assert.That(PlanarOutline.GetInteriorLineIndices(pieces, 1e-6).IsEmpty).IsTrue();
    }

    [Test]
    public async Task Should_bound_the_native_scan_without_truncating_a_larger_outline()
    {
        var pieces = Enumerable.Repeat<PlanarCurvePiece>(new PlanarCurvePiece.Point(default), 513).ToArray();
        pieces[0] = Line(0, 0, 10, 0);
        pieces[1] = Line(0, 5, 10, 5);
        pieces[511] = Line(2, 0, 2, 5);
        await Assert.That(PlanarOutline.GetInteriorLineIndices(pieces.AsSpan(0, 512), 1e-6).SequenceEqual([511])).IsTrue();
        await Assert.That(PlanarOutline.GetInteriorLineIndices(pieces, 1e-6).IsEmpty).IsTrue();
    }

    private static PlanarCurvePiece Line(double x0, double y0, double x1, double y1) =>
        new PlanarCurvePiece.Segment(new ProfileLine(new(x0, y0), new(x1, y1)));
}
