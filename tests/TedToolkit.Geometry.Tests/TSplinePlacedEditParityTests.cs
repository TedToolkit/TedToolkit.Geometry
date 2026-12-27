// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays engine/src/cmd/surface_tspline_tests.rs::moving_the_middle_point_lifts_the_sheet_by_its_blending_value,
// a_picked_plane_places_the_sheet_once_in_a_moved_occurrence and hostile_edits_are_refused_and_change_nothing.

namespace TedToolkit.Geometry.Tests;

internal sealed class TSplinePlacedEditParityTests
{
    [Test]
    public async Task Should_resolve_the_second_occurrence_once_and_leave_the_edited_cage_in_feature_coordinates()
    {
        var cage = TSplineSurface3d.CreateFlat(20, 20, 2, 2);
        // A picked plane centred at (85,5,10) belongs to the copy translated
        // by 80. The locally saved feature starts at (-5,-5,10) in that part.
        var placement = Shift(new(-5, -5, 10));
        var occurrence = Shift(new(80, 0, 0));
        Point3d pick = new(85, 5, 10);
        await Assert.That(cage.GetNearestControlPointIndex(pick, placement, occurrence) ?? -1).IsEqualTo(12);
        var raised = cage.MovePickedControlPoints([pick], new(0, 0, 9), placement, occurrence);
        var fitted = cage.MovePickedControlPointsTo([new(85.1, 5, 10)], [new(85, 5, 19)], placement, occurrence);
        await Assert.That(raised.ControlPoints.SequenceEqual(fitted.ControlPoints)).IsTrue();
        await Assert.That(raised.ControlPoints[12]).IsEqualTo(new Point3d(10, 10, 9));
        await Assert.That(cage.ControlPoints[12]).IsEqualTo(new Point3d(10, 10, 0));
        await Assert.That(occurrence.Transform(raised.PlaceCage(placement).ControlPoints[12]))
            .IsEqualTo(new Point3d(85, 5, 19));
    }

    [Test]
    public async Task Should_undo_the_occurrence_turn_before_following_the_feature_axes_and_sharing_corner_shifts()
    {
        var cage = TSplineSurface3d.CreateFlat(120, 120, 4, 4);
        // Local XYZ follows component YZX. Component XYZ follows world Y,-X,Z.
        var placement = new Transform3d(new(20, 5, 7), new(0, 1, 0), new(0, 0, 1));
        var occurrence = new Transform3d(new(100, 20, -6), new(0, 1, 0), new(-1, 0, 0));
        var lifted = cage.MovePickedControlPoints([new(35, 40, 61)], new(0, 9, 0), placement, occurrence);
        await Assert.That(lifted.ControlPoints[24]).IsEqualTo(new Point3d(60, 60, 9));
        var sheet = BrepPrimitives.CreatePlacedTSplineSheet(lifted, placement);
        var peak = occurrence.Transform(sheet.Faces[0].Surface.Evaluate(2, 2));
        await Assert.That(peak.OffsetFrom(new(35, 44, 61)).Length).IsLessThan(1e-10);

        // A pick on a frame vertex resolves to its visible corner. The hidden
        // corner takes the row share followed by the column share.
        var frame = occurrence.Transform(placement.Transform(cage.ControlPoints[0]));
        await Assert.That(cage.GetNearestControlPointIndex(frame, placement, occurrence) ?? -1).IsEqualTo(8);
        var edge = cage.MovePickedControlPointsTo([frame], [new(95, 46, 1)], placement, occurrence);
        await Assert.That(edge.ControlPoints[8]).IsEqualTo(new Point3d(0, 0, 6));
        // cage.rs::edge_share_line at zero has (Nf, Ne, Ni) = (1/4, 7/12, 1/6).
        // Each pass takes (1 - Ne) / Nf = 5/3 of the visible corner shift.
        await Assert.That(edge.ControlPoints[0].Z).IsEqualTo(6d * (5d / 3) * (5d / 3)).Within(1e-11);
        await Assert.That(edge.Evaluate(0, 0).Z).IsEqualTo(6d).Within(1e-12);
        await Assert.That(edge.Weights.SequenceEqual(cage.Weights)).IsTrue();
    }

    [Test]
    public async Task Should_keep_the_local_authoring_limit_separate_from_the_placed_coordinates_and_swap_in_one_snapshot()
    {
        var cage = TSplineSurface3d.CreateFlat(2, 1, 2, 1, 1);
        var corner = Shift(new(100_000, 0, 0));
        Point3d[] at = [new(100_000.1, 0, 0), new(100_000.9, 0, 0)];
        var swapped = cage.MovePickedControlPointsTo(at, [new(100_001, 0, 0), new(100_000, 0, 0)], corner);
        await Assert.That(swapped.ControlPoints[0]).IsEqualTo(new Point3d(1, 0, 0));
        await Assert.That(swapped.ControlPoints[1]).IsEqualTo(default(Point3d));
        await Assert.That(swapped.GetNearestControlPointIndex(new(100_001, 0, 0), corner) ?? -1).IsEqualTo(0);

        // At this origin both authored X values round to the same placed X.
        // Undoing the feature translation first would incorrectly pick vertex 1.
        var narrow = TSplineSurface3d.CreateFlat(1e-12, 1, 1, 1, 1);
        var next = new Point3d(Math.BitIncrement(100_000), 0, 0);
        await Assert.That(narrow.GetNearestControlPointIndex(next, corner) ?? -1).IsEqualTo(0);
        var moved = narrow.MovePickedControlPoints([next], new(1e-12, 0, 0), corner);
        await Assert.That(moved.ControlPoints[0].X).IsEqualTo(1e-12);
        await Assert.That(() => narrow.MovePickedControlPoints([next, new(100_000, 0, 0)], default, corner))
            .Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_use_the_occurrence_inverse_but_axis_dot_products_for_an_accepted_rounded_feature()
    {
        var cage = TSplineSurface3d.CreateFlat(1, 1, 1, 1, 1);
        const double tilt = 1e-8;
        var placement = new Transform3d(default, new(1, 0, 0), new(tilt, 1, 0), new(0, 0, 1));
        var scale = 1 + 1e-9;
        var occurrence = new Transform3d(new(80, 5, 10), new(scale, 0, 0), new(0, 1, 0), new(0, 0, 1));
        Point3d control = new(80, 5, 10);
        var shifted = cage.MovePickedControlPoints([control], new(scale, 0, 0), placement, occurrence);
        await Assert.That(shifted.ControlPoints[0].X).IsEqualTo(1d).Within(1e-13);
        await Assert.That(shifted.ControlPoints[0].Y).IsEqualTo(tilt).Within(1e-18);
        var placed = cage.MovePickedControlPointsTo([control], [new(80 + scale, 5, 10)], placement, occurrence);
        await Assert.That(placed.ControlPoints[0].OffsetFrom(new(1, tilt, 0)).Length).IsLessThan(1e-12);

        // A zero offset measured in component coordinates must be exactly
        // zero even if translating the control discarded some low bits.
        var tiny = TSplineSurface3d.CreateFlat(.00004, 1, 1, 1, 1);
        var far = Shift(new(100_000, 0, 0));
        var authored = far.Transform(tiny.ControlPoints[1]);
        var still = tiny.MovePickedControlPointsTo([authored], [authored], far);
        await Assert.That(still.ControlPoints.SequenceEqual(tiny.ControlPoints)).IsTrue();
    }

    [Test]
    public async Task Should_keep_all_original_controls_on_duplicate_invalid_frame_or_unrepresentable_input()
    {
        var cage = TSplineSurface3d.CreateFlat(120, 120, 4, 4);
        var copy = Shift(new(80, 0, 0));
        var moved = Shift(new(-60, -60, 0));
        Point3d[] duplicate = [new(80, 0, 0), new(80.1, 0, 0)];
        await Assert.That(() => cage.MovePickedControlPoints(duplicate, new(0, 0, 1), moved, copy)).Throws<ArgumentException>();
        await Assert.That(() => cage.MovePickedControlPointsTo(duplicate, [new(80, 0, 1), new(80, 0, 2)], moved, copy))
            .Throws<ArgumentException>();
        await Assert.That(() => cage.MovePickedControlPointsTo([duplicate[0]], [], moved, copy)).Throws<ArgumentException>();
        await Assert.That(() => cage.MovePickedControlPointsTo([duplicate[0]], [new(80, 0, double.NaN)], moved, copy))
            .Throws<ArgumentException>();
        await Assert.That(() => cage.MovePickedControlPoints([duplicate[0]], new(1e300, 0, 0), moved, copy))
            .Throws<NotSupportedException>();
        var reflected = new Transform3d(default, new(1, 0, 0), new(0, 1, 0), new(0, 0, -1));
        await Assert.That(() => cage.MovePickedControlPoints([duplicate[0]], default, reflected, copy)).Throws<ArgumentException>();
        var singular = new Transform3d(default, new(1, 0, 0), new(1, 0, 0));
        await Assert.That(() => cage.MovePickedControlPoints([duplicate[0]], default, moved, singular)).Throws<ArgumentException>();
        var small = new Transform3d(default, new(1, 0, 0), new(0, 1, 0), new(0, 0, Math.BitDecrement(1e-14)));
        await Assert.That(() => cage.GetNearestControlPointIndex(default, moved, small)).Throws<ArgumentException>();
        var atLimit = new Transform3d(default, new(1, 0, 0), new(0, 1, 0), new(0, 0, 1e-14));
        await Assert.That(cage.GetNearestControlPointIndex(default, moved, atLimit) ?? -1).IsEqualTo(24);
        await Assert.That(cage.ControlPoints[24].Z).IsEqualTo(0d);
    }

    private static Transform3d Shift(Point3d origin) => new(origin, new(1, 0, 0), new(0, 1, 0));
}
