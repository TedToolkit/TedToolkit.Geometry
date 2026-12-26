// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-forms/src/form_cage/pull.rs::tests.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormTargetPullParityTests
{
    private const double On = 1e-9;
    private static readonly Vector3d Up = new(0, 0, 1);

    [Test]
    [Arguments(.04)]
    [Arguments(.001)]
    [Arguments(.5)]
    public async Task Should_land_a_glancing_line_far_along_the_plane(double rise)
    {
        var run = Math.Sqrt(1 - rise * rise);
        var start = new FormPullStart(new(0, 0, 1e-6), new(run, 0, rise));
        var landed = FormTargetPull.Land([start], 1, On, Plane).Single();
        var point = landed.Point ?? throw new InvalidOperationException("Expected an offset on the plane.");
        await Assert.That(point.Z).IsEqualTo(1d).Within(On);
        await Assert.That(point.X).IsEqualTo(run * ((1 - 1e-6) / rise)).Within(1.01 * On / rise);
        await Assert.That(point.Y).IsEqualTo(0d);
    }

    [Test]
    public async Task Should_keep_query_order_when_the_first_walk_lands_and_the_next_changes_its_closest_face()
    {
        var calls = new List<int>();
        FormTargetProbe?[] Corner(ReadOnlySpan<Point3d> p)
        {
            calls.Add(p.Length);
            return p.ToArray().Select(point => point.Y < 0 ? (FormTargetProbe?)null :
                point.X <= point.Y ? new(new(0, point.Y, 0), FormTargetSide.Outside, new(1, 0, 0)) :
                new(new(point.X, 0, 0), FormTargetSide.Outside, new(0, 1, 0))).ToArray();
        }

        var results = FormTargetPull.Land([new(new(1, 1, 0)), new(new(.6, .8, 0)), new(new(1, -1, 0))],
            1, On, Corner);
        await Assert.That(calls.SequenceEqual([3, 1, 1])).IsTrue();
        await Assert.That(results[0].Status).IsEqualTo(FormPullStatus.Landed);
        await Assert.That(results[1].Point == new Point3d(1, 1, 0)).IsTrue();
        await Assert.That(results[2].Status).IsEqualTo(FormPullStatus.Unmeasured);
        await Assert.That(results[2].Distance).IsNull();
    }

    [Test]
    public async Task Should_find_the_bracketed_offset_of_a_radius_five_ball()
    {
        var line = new Vector3d(0, 0, 1);
        var start = FormTargetPull.StartOnSolidLine(new(0, 4, 3), line,
            FormTargetSide.Outside, FormTargetSide.Inside, 1, On);
        var hit = FormTargetPull.Land([start ?? throw new InvalidOperationException("No crossing.")], 1, On, Ball);
        var p = hit[0].Point ?? throw new InvalidOperationException("The walk missed.");
        await Assert.That(p.Z).IsEqualTo(Math.Sqrt(20)).Within(2e-9);
        await Assert.That(p.Y).IsEqualTo(4d);
        await Assert.That(FormTargetPull.StartOnSolidLine(default, line, FormTargetSide.Outside,
            FormTargetSide.Outside, 1, On)).IsNull();

        static FormTargetProbe?[] Ball(ReadOnlySpan<Point3d> points)
        {
            var p = points[0];
            var length = Math.Sqrt(16 + p.Z * p.Z);
            return [new(new(0, 20 / length, p.Z * (5 / length)), FormTargetSide.Outside)];
        }
    }

    [Test]
    public async Task Should_remember_the_best_miss_and_distinguish_unavailable_target_measurements()
    {
        var calls = 0;
        var results = FormTargetPull.Land([new(new(.1, 0, 0))], 1, On, Slabs);
        await Assert.That(calls).IsEqualTo(64);
        await Assert.That(results[0].Status).IsEqualTo(FormPullStatus.Missed);
        await Assert.That(results[0].Distance ?? 1).IsLessThan(.501);
        await Assert.That(results[0].Point).IsNull();
        var miss = FormTargetPull.Land([new(default)], 1, On, _ => [null]);
        await Assert.That(miss[0].Status).IsEqualTo(FormPullStatus.Unmeasured);
        await Assert.That(miss[0].Distance).IsNull();

        FormTargetProbe?[] Slabs(ReadOnlySpan<Point3d> points)
        {
            calls++;
            var x = points[0].X;
            var wall = x < 0 ? -.5 : .5;
            var side = Math.Abs(Math.Abs(x) - .5) <= On ? FormTargetSide.On
                : Math.Abs(x) < .5 ? FormTargetSide.Outside : FormTargetSide.Inside;
            return [new(new(wall, 0, 0), side, new(x < 0 ? 1 : -1, 0, 0))];
        }
    }

    [Test]
    public async Task Should_choose_the_original_side_of_a_sheet_and_keep_zero_offsets_unmeasured()
    {
        var p = new Point3d(1, 2, -3);
        var foot = new Point3d(1, 2, 0);
        var sheet = FormTargetPull.StartOnSheetLine(p, foot, Up, Up, On);
        await Assert.That(sheet?.Point.Z ?? 0).IsEqualTo(-1e-6);
        await Assert.That(FormTargetPull.StartOnSheetLine(foot, foot, Up, null, On)).IsNull();
        await Assert.That(FormTargetPull.StartOnSheetLine(foot, foot, Up, Up, On)?.Point.Z ?? 0).IsEqualTo(1e-6);
        await Assert.That(FormTargetPull.TryStartNearest(p, new(foot, FormTargetSide.Inside), -1, On, out var first)).IsTrue();
        await Assert.That(first.Point).IsEqualTo(new Point3d(1, 2, -1));
        await Assert.That(FormTargetPull.SideProbe(p, foot, On)?.Z ?? 0).IsEqualTo(-1e-6).Within(1e-15);
        await Assert.That(FormTargetPull.SideProbe(foot, foot, On)).IsNull();
        var direct = FormTargetPull.Land([new(foot)], 0, On, _ => throw new InvalidOperationException());
        await Assert.That(direct[0].Point == foot).IsTrue();
        await Assert.That(FormTargetPull.CrossesTarget(p, new(1, 2, 3), [p, new(1, 2, 3)], On)).IsFalse();
        await Assert.That(FormTargetPull.CrossesTarget(p, new(1, 2, 3), [foot], On)).IsTrue();
    }

    [Test]
    public async Task Should_measure_three_times_to_find_an_edge_direction_and_bound_the_line_step()
    {
        var passes = 0;
        var result = FormTargetPull.GetRaiseDirections(
            [new(default), new(default, new(1, 0, 0)), new(default)], 1, points =>
            {
                passes++;
                var p = points[0];
                return [Math.Abs(p.X) <= Math.Abs(p.Z)
                    ? new(new(0, 0, p.Z), FormTargetSide.Outside, new(1, 0, 0))
                    : new(new(p.X, 0, 0), FormTargetSide.Outside, Up), OnPlane(points[1]), null];
            });
        await Assert.That(passes).IsEqualTo(3);
        await Assert.That(result[0]?.X ?? 0).IsEqualTo(Math.Sqrt(.5)).Within(1e-12);
        await Assert.That(result[0]?.Z ?? 0).IsEqualTo(Math.Sqrt(.5)).Within(1e-12);
        await Assert.That(result[1] == new Vector3d(20, 0, 0)).IsTrue();
        await Assert.That(result[2]).IsNull();
        Point3d[] before = [new(1, 2, 3), default];
        var after = FormTargetPull.Raise(before, [Up, new(3, 4, 0)], [.5, 2]);
        await Assert.That(after[0]).IsEqualTo(new Point3d(1, 2, 3.5));
        await Assert.That(FormTargetPull.LargestMove(before, after)).IsEqualTo(10d);
        await Assert.That(FormTargetPull.LargestMove([], [])).IsEqualTo(0d);
    }

    [Test]
    public async Task Should_keep_the_fold_normals_and_map_symmetry_twins_back_through_the_same_inverse()
    {
        Point3d[] points = [new(-2, 0, 0), default, new(0, 1, 0), new(-2, 1, 0), new(0, 0, -1), new(0, 1, -1), new(9, 9, 9)];
        var normals = FormTargetPull.PointNormals(points, [[0, 1, 2, 3], [1, 4, 5, 2]]);
        await Assert.That(normals[1]?.X ?? 0).IsEqualTo(1 / Math.Sqrt(5)).Within(1e-12);
        await Assert.That(normals[1]?.Z ?? 0).IsEqualTo(2 / Math.Sqrt(5)).Within(1e-12);
        await Assert.That(normals[6]).IsNull();
        FormControlMove[] rest = [new(4, new(1, 0, 0)), new(7, new(-1, 0, 0))];
        FormControlMove[] moved = [new(4, new(1, 0, 1)), new(7, new(-1, 0, 1)), new(9, default)];
        var shifts = FormTargetPull.Lever(rest, moved, new FormPullInverse([4, 7], [[2, -.5], [.25, 1]]));
        await Assert.That(shifts.Length).IsEqualTo(2);
        await Assert.That(shifts[0]).IsEqualTo(new FormControlDisplacement(4, new(0, 0, 1.5)));
        await Assert.That(shifts[1]).IsEqualTo(new FormControlDisplacement(7, new(0, 0, 1.25)));
        await Assert.That(FormTargetPull.Lever(rest, rest).Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_validate_inputs_before_the_zero_offset_shortcut_and_refuse_a_missing_reply()
    {
        await Assert.That(() => FormTargetPull.Land([new(default, default(Vector3d))], 0, On, Plane)).Throws<ArgumentException>();
        await Assert.That(() => FormTargetPull.Land([new(new(1, 1, 100001))], 0, On, Plane)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => FormTargetPull.Land([], 1000.1, On, Plane)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => FormTargetPull.Land([], 1, 0, Plane)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => FormTargetPull.Land([new(default)], 1, On, _ => [])).Throws<ArgumentException>();
        await Assert.That(FormTargetPull.TryStartNearest(default, new(default, FormTargetSide.On), 1, On, out _)).IsFalse();
        await Assert.That(FormTargetPull.TryStartNearest(default, new(default, FormTargetSide.On), 0, On, out _)).IsTrue();
        await Assert.That(FormTargetPull.SignedDistance(default, new(default, FormTargetSide.On))).IsNull();
    }

    private static FormTargetProbe OnPlane(Point3d p) => new(new(p.X, p.Y, 0), p.Z switch
    {
        > On => FormTargetSide.Outside,
        < -On => FormTargetSide.Inside,
        _ => FormTargetSide.On,
    }, Up);

    private static FormTargetProbe?[] Plane(ReadOnlySpan<Point3d> points) =>
        points.ToArray().Select(p => (FormTargetProbe?)OnPlane(p)).ToArray();
}
