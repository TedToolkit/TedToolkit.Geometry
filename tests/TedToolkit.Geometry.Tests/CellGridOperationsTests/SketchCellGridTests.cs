// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays sketched-cell cases in solidcore/src/cell_grid/tests.rs and solidcore-ops/src/cell_grid.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.CellGridOperationsTests;

internal sealed class SketchCellGridTests
{
    private static readonly CellGridSpecificationRecord SquareGrid = new(Web: 2, Anchor: new(5, 5),
        Clipping: CellGridClippingRecord.Whole);

    [Test]
    public async Task Should_plan_the_native_portable_square_and_keep_its_exact_centers()
    {
        var source = new SketchCellRecord(Rect(0, 0, 10, 10), 12, 12);
        var cell = JsonSerializer.Deserialize<SketchCellRecord>(JsonSerializer.Serialize(source)) ??
            throw new InvalidOperationException("The sketched cell must round-trip as a typed record.");
        var settings = SquareGrid with { Shape = CellGridShapeRecord.RegularPolygon, Size = double.NaN, Sides = 0 };
        var plan = CellGridOperations.PlanSketch([Rect(0, 0, 40, 40)], cell, settings);
        await Assert.That((plan.WholeCount, plan.PartialCount, plan.OpenArea)).IsEqualTo((9, 0, 900d));
        await Assert.That(plan.Warnings.IsEmpty).IsTrue();
        await Assert.That(plan.Cells.Select(opening => (opening.I, opening.J)).SequenceEqual(
            [(0L, 0L), (1L, 0L), (2L, 0L), (0L, 1L), (1L, 1L), (2L, 1L), (0L, 2L), (1L, 2L), (2L, 2L)])).IsTrue();
        var center = CellGridOperations.GetSketchCenter(settings, cell, new(2, 1));
        await Assert.That(center).IsEqualTo(new Coordinate2(29, 17));
        await Assert.That(center).IsEqualTo(plan.Cells.Single(item => (item.I, item.J) == (2L, 1L)).Center);
        await Assert.That(plan.Cells.All(item => item.Loops.Length == 1 && item.Loops[0].Segments.All(piece => piece is ProfileLineRecord))).IsTrue();
    }

    [Test]
    [Arguments(0d, 42)]
    [Arguments(.5, 39)]
    public async Task Should_tile_an_asymmetric_line_arc_cell_on_the_native_staggered_lattice(double stagger, int count)
    {
        var spec = SquareGrid with { Anchor = default };
        var plan = CellGridOperations.PlanSketch([Rect(0, 0, 100, 100)], ArcL() with { Stagger = stagger }, spec);
        await Assert.That((plan.WholeCount, plan.PartialCount)).IsEqualTo((count, 0));
        await Assert.That(plan.OpenArea).IsEqualTo(count * (64 + 2 * Math.PI)).Within(1e-9);
        await Assert.That(plan.Warnings.IsEmpty).IsTrue();
        var rows = plan.Cells.Where(cell => cell.I == 0 && cell.J is 0 or 1).ToArray();
        await Assert.That(rows.Select(cell => cell.Center).SequenceEqual([new(0, 0), new(14 * stagger, 16)])).IsTrue();
        foreach (var row in rows)
        {
            var arc = row.Loops.Single().Segments.OfType<ProfileArcRecord>().Single();
            await Assert.That(arc.Center).IsEqualTo(new Coordinate2(row.Center.X + 2, row.Center.Y + 10));
            await Assert.That((arc.Radius, arc.SweepRadians)).IsEqualTo((2d, Math.PI));
            var loop = PlanarProfileConverter.ToKernel(row.Loops[0]);
            await Assert.That(loop.IsClosed(1e-10)).IsTrue();
            await Assert.That(loop.GetSignedArea().Value).IsEqualTo(row.Area).Within(1e-10);
        }
    }

    [Test]
    public async Task Should_place_the_analytic_arc_centroid_and_then_apply_signed_grid_rotation()
    {
        var cell = ArcL() with { Origin = null, Stagger = .5 };
        var spec = SquareGrid with { Anchor = new(50, 50) };
        var plan = CellGridOperations.PlanSketch([Rect(0, 0, 100, 100)], cell, spec);
        var first = plan.Cells.Single(item => (item.I, item.J) == (0L, 0L));
        var area = 64 + 2 * Math.PI;
        var centroidX = (40 * 5 + 24 * 2 + 2 * Math.PI * 2) / area;
        var centroidY = (40 * 2 + 24 * 7 + 2 * Math.PI * (10 + 8 / (3 * Math.PI))) / area;
        var line = first.Loops.Single().Segments.OfType<ProfileLineRecord>().First();
        await Assert.That(line.Start.X).IsEqualTo(50 - centroidX).Within(1e-12);
        await Assert.That(line.Start.Y).IsEqualTo(50 - centroidY).Within(1e-12);
        var centerSpec = spec with { Anchor = new(10, 20) };
        await Assert.That(CellGridOperations.GetSketchCenter(centerSpec, cell, new(2, 3))).IsEqualTo(new Coordinate2(59, 68));
        var turned = centerSpec with { AngleRadians = Math.PI / 2 };
        var center = CellGridOperations.GetSketchCenter(turned, cell, new(2, 3));
        await Assert.That(center.X).IsEqualTo(-38d).Within(1e-12);
        await Assert.That(center.Y).IsEqualTo(69d).Within(1e-12);
        var negative = CellGridOperations.GetSketchCenter(turned, cell, new(-2, -3));
        await Assert.That(negative.X).IsEqualTo(58d).Within(1e-12);
        await Assert.That(negative.Y).IsEqualTo(-29d).Within(1e-12);
    }

    [Test]
    public async Task Should_reflect_odd_cells_and_preserve_counterclockwise_arc_lifts()
    {
        var cell = ArcL() with { PitchX = 22, Flip = true };
        var plan = CellGridOperations.PlanSketch([Rect(-50, -50, 150, 150)], cell, SquareGrid with { Anchor = default });
        foreach (var (i, j, x) in new[] { (0L, 0L, 2d), (1L, 0L, 20d), (0L, 1L, -2d), (1L, 1L, 24d), (-1L, 0L, -24d) })
        {
            var placed = plan.Cells.Single(item => item.I == i && item.J == j);
            var shape = PlanarProfileConverter.ToKernel(placed.Loops.Single());
            await Assert.That(shape.IsClosed(1e-10)).IsTrue();
            await Assert.That(shape.GetSignedArea().Value).IsEqualTo(64 + 2 * Math.PI).Within(1e-10);
            var cap = placed.Loops[0].Segments.OfType<ProfileArcRecord>().Single();
            await Assert.That(cap.Center).IsEqualTo(new Coordinate2(x, 10 + 16 * j));
            await Assert.That((cap.Radius, cap.SweepRadians)).IsEqualTo((2d, Math.PI));
        }
    }

    [Test]
    public async Task Should_clip_the_l_cell_to_the_native_top_row_and_keep_bounded_circle_arcs()
    {
        var spec = SquareGrid with { Anchor = default, Clipping = CellGridClippingRecord.Free };
        var cell = ArcL();
        var plan = CellGridOperations.PlanSketch([Rect(0, 0, 100, 100)], cell, spec);
        var row = plan.Cells.Where(item => item.J == 6).ToArray();
        await Assert.That(row.Length).IsEqualTo(8);
        await Assert.That(row.All(item => item.Kind == CellOpeningKindRecord.Free)).IsTrue();
        await Assert.That(row.Sum(item => item.Area)).IsEqualTo(288d).Within(1e-10);
        var cut = CellGridOperations.PlanSketch([Rect(-1, -1, 11, 11)], cell, spec).Cells.Single();
        await Assert.That(cut.Area).IsEqualTo(64 + 2 * Math.PI - 4 * Math.PI / 3 + Math.Sqrt(3)).Within(1e-10);
        var trimmed = PlanarProfileConverter.ToKernel(cut.Loops.Single());
        await Assert.That(trimmed.IsClosed(1e-10)).IsTrue();
        await Assert.That(trimmed.Segments.OfType<ProfileArc>().Count()).IsEqualTo(2);
        var chord = trimmed.Segments.OfType<ProfileLine>().Single(line => line.Start.Y == 11 && line.End.Y == 11);
        await Assert.That(chord.Start.DistanceTo(chord.End)).IsEqualTo(2 * Math.Sqrt(3)).Within(1e-10);
        var whole = CellGridOperations.PlanSketch([Rect(0, 0, 100, 100)], cell, spec with { Clipping = CellGridClippingRecord.Whole });
        await Assert.That(whole.Cells.All(item => item.J < 6)).IsTrue();
    }

    [Test]
    public async Task Should_apply_the_mode_of_each_boundary_and_keep_the_clockwise_keepout()
    {
        var cell = new SketchCellRecord(Rect(0, 0, 10, 10), 12, 12);
        var keepout = Rect(4, 4, 6, 6);
        var freeHole = SquareGrid with { KeepoutClipping = CellGridClippingRecord.Free };
        var partial = CellGridOperations.PlanSketch([Rect(-1, -1, 11, 11), keepout], cell, freeHole).Cells.Single();
        await Assert.That((partial.Area, partial.Kind)).IsEqualTo((96d, CellOpeningKindRecord.Free));
        var signedAreas = partial.Loops.Select(loop => PlanarProfileConverter.ToKernel(loop).GetSignedArea().Value).ToArray();
        await Assert.That(signedAreas.SequenceEqual([100d, -4d])).IsTrue();
        var wholeHole = freeHole with { Clipping = CellGridClippingRecord.Free, KeepoutClipping = CellGridClippingRecord.Whole };
        var refused = CellGridOperations.PlanSketch([Rect(-1, -1, 11, 11), keepout], cell, wholeHole);
        var both = CellGridOperations.PlanSketch([Rect(-1, -1, 9, 11), keepout], cell, freeHole);
        await Assert.That(refused.Cells.IsEmpty && both.Cells.IsEmpty).IsTrue();
    }

    [Test]
    public async Task Should_respect_the_native_arc_field_whole_margin_and_circular_free_clip()
    {
        var cell = new SketchCellRecord(Rect(0, 0, 10, 10), 12, 12);
        var spec = SquareGrid with { Anchor = new(50, 50) };
        var circle = new PlanarProfileLoopRecord([new ProfileArcRecord(new(50, 50), 30, 0, Math.Tau)]);
        var whole = CellGridOperations.PlanSketch([circle], cell, spec);
        var free = CellGridOperations.PlanSketch([circle], cell, spec with { Clipping = CellGridClippingRecord.Free });
        await Assert.That(whole.WholeCount).IsEqualTo(13);
        await Assert.That(free.WholeCount).IsEqualTo(13);
        await Assert.That(free.PartialCount).IsGreaterThan(0);
        await Assert.That(free.OpenArea > whole.OpenArea && free.OpenArea < Math.PI * 900).IsTrue();
        await Assert.That(free.Cells.Where(item => item.Kind == CellOpeningKindRecord.Free)
            .SelectMany(item => item.Loops).SelectMany(loop => loop.Segments).OfType<ProfileArcRecord>().All(arc => arc.Radius == 30)).IsTrue();

        var margin = SquareGrid with { Margin = 3 };
        var rectangle = Rect(0, 0, 100, 100);
        var clear = CellGridOperations.PlanSketch([rectangle], cell, margin);
        var holed = CellGridOperations.PlanSketch([rectangle, Rect(40, 40, 60, 60)], cell, margin);
        await Assert.That((clear.WholeCount, holed.WholeCount)).IsEqualTo((49, 40));
    }

    [Test]
    public async Task Should_check_both_sketch_shapes_for_overlap_and_the_exact_web_before_planning()
    {
        PlanarProfileLoopRecord[] field = [Rect(0, 0, 100, 100)];
        var anchored = SquareGrid with { Anchor = default };
        var cell = ArcL();
        var plan = CellGridOperations.PlanSketch(field, cell, anchored with { Web = 3.9 });
        await Assert.That(plan.WholeCount).IsEqualTo(42);
        await Assert.That(() => CellGridOperations.PlanSketch(field, cell, anchored with { Web = 4.5 })).Throws<ArgumentException>();
        await Assert.That(() => CellGridOperations.PlanSketch([], cell with { PitchX = 8 }, anchored)).Throws<ArgumentException>();
        await Assert.That(() => CellGridOperations.PlanSketch(field, cell with { PitchX = 19, Flip = true }, anchored)).Throws<ArgumentException>();
        var touching = new SketchCellRecord(Rect(0, 0, 10, 10), 10, 10);
        var tiled = CellGridOperations.PlanSketch(field, touching, SquareGrid with { Web = 0 });
        await Assert.That((tiled.WholeCount, tiled.PartialCount, tiled.OpenArea)).IsEqualTo((100, 0, 10000d));
    }

    [Test]
    public async Task Should_validate_shared_placement_and_refuse_snap_before_reading_a_profile()
    {
        var invalid = new SketchCellRecord(new([]), 12, 12);
        var snap = SquareGrid with { Clipping = CellGridClippingRecord.Snap };
        var keepoutSnap = SquareGrid with { KeepoutClipping = CellGridClippingRecord.Snap };
        foreach (var config in new[] { snap, keepoutSnap })
        {
            var error = await Assert.That(() => CellGridOperations.PlanSketch([Rect(0, 0, 40, 40)], invalid, config)).Throws<ArgumentException>();
            if (error is null)
                throw new InvalidOperationException("A Snap boundary must refuse.");
            await Assert.That(error.Message.StartsWith("Snap needs", StringComparison.Ordinal)).IsTrue();
        }
        await Assert.That(CellGridOperations.GetSketchCenter(SquareGrid with { Web = double.NaN }, invalid, new(2, 1)))
            .IsEqualTo(new Coordinate2(29, 17));
        await Assert.That(CellGridOperations.GetSketchCenter(snap with { SnapInset = 3 }, invalid, new(2, 1)))
            .IsEqualTo(new Coordinate2(29, 17));
        foreach (var config in new[] { SquareGrid with { SnapInset = 1 }, SquareGrid with { Irregularity = 2 }, SquareGrid with { CornerRadius = -1 },
            SquareGrid with { Margin = double.NaN }, SquareGrid with { AngleRadians = double.PositiveInfinity } })
            await Assert.That(() => CellGridOperations.GetSketchCenter(config, invalid, default)).Throws<ArgumentException>();
        await Assert.That(() => CellGridOperations.GetSketchCenter(SquareGrid, invalid with { Stagger = 1.5 }, default)).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_refuse_open_crossed_and_nonanalytic_cells_and_bound_the_candidate_search()
    {
        var rectangle = Rect(0, 0, 100, 100);
        var cell = ArcL();
        var bowTie = Polygon(new(0, 0), new(10, 10), new(10, 0), new(0, 10));
        var open = new PlanarProfileLoopRecord([new ProfileLineRecord(new(0, 0), new(1, 0))]);
        var conic = new PlanarProfileLoopRecord([new ProfileConicRecord(new(0, 0), new(5, 8), new(10, 0), .7),
            new ProfileLineRecord(new(10, 0), default)]);
        foreach (var profile in new[] { bowTie, open, conic })
            await Assert.That(() => CellGridOperations.PlanSketch([rectangle], cell with { Profile = profile }, SquareGrid)).Throws<ArgumentException>();
        var tiny = new SketchCellRecord(Rect(0, 0, .01, .01), .02, .02);
        await Assert.That(() => CellGridOperations.PlanSketch([Rect(0, 0, 1e6, 1e6)], tiny, SquareGrid with { Web = 0 }))
            .Throws<InvalidOperationException>();
        await Assert.That(() => CellGridOperations.PlanSketch([rectangle], cell, SquareGrid, new CancellationToken(true)))
            .Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_match_the_native_conic_free_field_with_a_sketch_of_the_same_square()
    {
        var field = new PlanarProfileLoopRecord([
            new ProfileLineRecord(new(-3, -2), new(3, -2)), new ProfileLineRecord(new(3, -2), new(3, 0)),
            new ProfileConicRecord(new(3, 0), new(0, 3.2), new(-3, 0), .8), new ProfileLineRecord(new(-3, 0), new(-3, -2)),
        ]);
        var spec = new CellGridSpecificationRecord(CellGridShapeRecord.Square, Size: 5, Web: 5,
            Clipping: CellGridClippingRecord.Free);
        var cell = new SketchCellRecord(Rect(-2.5, -2.5, 2.5, 2.5), 10, 10);
        var plan = CellGridOperations.PlanSketch([field], cell, spec);
        var values = (await CurvatureSampleReference.Read())["cell-field-free-conic"];
        var opening = plan.Cells.Single();
        await Assert.That((plan.WholeCount, plan.PartialCount, plan.Warnings.Length))
            .IsEqualTo(((int)values[1], (int)values[2], (int)values[4]));
        await Assert.That((opening.I, opening.J, opening.Kind, opening.Center.X, opening.Center.Y))
            .IsEqualTo(((long)values[5], (long)values[6], (CellOpeningKindRecord)(int)values[7], values[8], values[9]));
        await Assert.That(plan.OpenArea).IsEqualTo(values[3]).Within(1e-10);
        await Assert.That(opening.Area).IsEqualTo(values[10]).Within(1e-10);
        var loop = opening.Loops.Single();
        var kernel = PlanarProfileConverter.ToKernel(loop);
        await Assert.That(kernel.IsClosed(1e-8)).IsTrue();
        await Assert.That(kernel.GetSignedArea().Value).IsEqualTo(values[10]).Within(1e-10);
        var lines = loop.Segments.Cast<ProfileLineRecord>().ToArray();
        await Assert.That(lines.Length).IsEqualTo((int)values[12]);
        // A closed loop can start on any of its directed pieces.
        var rotation = Enumerable.Range(0, lines.Length).FirstOrDefault(index => Matches(lines[index], 13), -1);
        await Assert.That(rotation).IsGreaterThanOrEqualTo(0);
        await Assert.That(Enumerable.Range(0, lines.Length).All(index =>
            Matches(lines[(index + rotation) % lines.Length], 13 + 6 * index))).IsTrue();

        bool Matches(ProfileLineRecord line, int offset) => values[offset] == 0 &&
            Math.Abs(line.Start.X - values[offset + 1]) <= 1e-8 && Math.Abs(line.Start.Y - values[offset + 2]) <= 1e-8 &&
            Math.Abs(line.End.X - values[offset + 3]) <= 1e-8 && Math.Abs(line.End.Y - values[offset + 4]) <= 1e-8;
    }

    [Test]
    [Arguments(.0004, false)]
    [Arguments(.003, true)]
    public async Task Should_keep_whole_cells_only_after_measuring_the_original_bezier_boundary(double gap, bool clears)
    {
        // The roof is y=1-x²/16. Distance from the disk center has its minimum at x=0.
        // Thus the disk and the original curve are exactly 'gap' apart before rounding.
        var field = BezierRoof();
        var cell = ClearanceDisk();
        var spec = SquareGrid with { Anchor = new(0, .75 - gap) };
        var free = CellGridOperations.PlanSketch([field], cell, spec with { Clipping = CellGridClippingRecord.Free });
        await Assert.That((free.WholeCount, free.PartialCount, free.Warnings.Length)).IsEqualTo((1, 0, 1));
        var whole = CellGridOperations.PlanSketch([field], cell, spec);
        await Assert.That((whole.WholeCount, whole.PartialCount, whole.Warnings.Length)).IsEqualTo((clears ? 1 : 0, 0, 1));
        if (clears)
        {
            await Assert.That(whole.Cells.Single().Loops.Single().Segments.Single() is ProfileArcRecord { Radius: .25 }).IsTrue();
            var kept = CellGridOperations.PlanSketch([field], cell, spec with { Margin = .001 });
            var refused = CellGridOperations.PlanSketch([field], cell, spec with { Margin = .004 });
            await Assert.That((kept.WholeCount, refused.WholeCount)).IsEqualTo((1, 0));
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_charge_the_original_curve_only_to_its_nested_keepout_mode(bool holeFirst)
    {
        var outer = Rect(-6, -4, 6, 4);
        var hole = BezierRoof();
        PlanarProfileLoopRecord[] field = holeFirst ? [hole, outer] : [outer, hole];
        var cell = ClearanceDisk();
        var spec = SquareGrid with { Anchor = new(0, 1.2504), KeepoutClipping = CellGridClippingRecord.Free };
        var freeHole = CellGridOperations.PlanSketch(field, cell, spec);
        await Assert.That((freeHole.WholeCount, freeHole.PartialCount, freeHole.Warnings.Length)).IsEqualTo((1, 0, 1));
        var fullHole = spec with { Clipping = CellGridClippingRecord.Free, KeepoutClipping = CellGridClippingRecord.Whole };
        var refused = CellGridOperations.PlanSketch(field, cell, fullHole);
        var clear = CellGridOperations.PlanSketch(field, cell, fullHole with { Anchor = new(0, 1.253) });
        await Assert.That((refused.WholeCount, refused.PartialCount, clear.WholeCount, clear.PartialCount)).IsEqualTo((0, 0, 1, 0));
    }

    [Test]
    public async Task Should_keep_the_small_centroid_contribution_of_a_shallow_native_arc()
    {
        const double radius = 5e8;
        const double sweep = 8e-5;
        var center = new Coordinate2(2e4, 1000 - radius * Math.Cos(sweep / 2));
        var arc = new ProfileArcRecord(center, radius, Math.PI / 2 - sweep / 2, sweep);
        var kernelArc = (ProfileArc)PlanarProfileConverter.ToKernel(arc);
        var profile = new PlanarProfileLoopRecord([new ProfileLineRecord(default, new(4e4, 0)),
            new ProfileLineRecord(new(4e4, 0), new(kernelArc.Start.X, kernelArc.Start.Y)), arc,
            new ProfileLineRecord(new(kernelArc.End.X, kernelArc.End.Y), default)]);
        var cell = new SketchCellRecord(profile, 5e4, 1100);
        var plan = CellGridOperations.PlanSketch([Rect(-3e4, -2e3, 3e4, 2e3)], cell, SquareGrid with { Anchor = default });
        var line = (ProfileLineRecord)plan.Cells.Single(item => item.I == 0 && item.J == 0).Loops.Single().Segments[0];
        var cap = radius * radius * sweep * sweep * sweep / 12;
        var y = (4e7 * 500 + cap * (1000 + .2 * radius * (sweep / 2) * (sweep / 2))) / (4e7 + cap);
        await Assert.That(line.Start.X).IsEqualTo(-2e4).Within(1e-5);
        await Assert.That(line.Start.Y).IsEqualTo(-y).Within(1e-5);
    }

    private static SketchCellRecord ArcL() => new(new([
        new ProfileLineRecord(default, new(10, 0)), new ProfileLineRecord(new(10, 0), new(10, 4)),
        new ProfileLineRecord(new(10, 4), new(4, 4)), new ProfileLineRecord(new(4, 4), new(4, 10)),
        new ProfileArcRecord(new(2, 10), 2, 0, Math.PI), new ProfileLineRecord(new(0, 10), default),
    ]), 14, 16, Origin: default(Coordinate2));

    private static PlanarProfileLoopRecord BezierRoof() => new([
        new ProfileLineRecord(new(-4, -3), new(4, -3)), new ProfileLineRecord(new(4, -3), new(4, 0)),
        new ProfileBezierRecord([new(4, 0), new(0, 2), new(-4, 0)]), new ProfileLineRecord(new(-4, 0), new(-4, -3)),
    ]);

    private static SketchCellRecord ClearanceDisk() => new(new([new ProfileArcRecord(default, .25, 0, Math.Tau)]), 10, 10,
        Origin: default(Coordinate2));

    private static PlanarProfileLoopRecord Rect(double minX, double minY, double maxX, double maxY) =>
        Polygon(new(minX, minY), new(maxX, minY), new(maxX, maxY), new(minX, maxY));

    private static PlanarProfileLoopRecord Polygon(params Coordinate2[] points) =>
        new([.. points.Select((start, i) => new ProfileLineRecord(start, points[(i + 1) % points.Length]))]);
}
