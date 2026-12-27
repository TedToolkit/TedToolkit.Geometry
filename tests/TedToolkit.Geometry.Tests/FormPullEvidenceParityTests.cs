// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays engine/src/cmd/forms_prototype/pull.rs:1157,1172,1252,1277,1316,1346.
// Also exercises solidcore-forms/src/form_cage/pull.rs:916 at the tied edge station.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Tests;

internal sealed class FormPullEvidenceParityTests
{
    [Test]
    [Arguments(0d)]
    [Arguments(1d)]
    public async Task Should_report_the_installed_controls_at_the_round_rim_but_judge_the_whole_limit_separately(double offset)
    {
        var target = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(0, 0, -15)), 10, 30);
        var net = Block(40);
        var edit = Apply(target, net, new(offset));
        var fit = edit.Fit ?? throw new InvalidOperationException("The control edit needs a fit.");
        await Assert.That(fit.Positions.Length).IsEqualTo(net.Controls.Length);
        await Assert.That(fit.Raised).IsEqualTo(0);
        foreach (var move in fit.Positions)
        {
            var p = edit.Cage.Controls[move.Index];
            var radial = Math.Max(0, double.Hypot(p.X, p.Y) - 10);
            var axial = Math.Max(0, Math.Abs(p.Z) - 15);
            await Assert.That(double.Hypot(radial, axial)).IsEqualTo(offset).Within(1e-6);
            await Near(p, move.Position);
        }
        await CheckDistance(edit, offset);
        // The eight controls lie on the prescribed shell. Their convex
        // limit rounds the corners and cuts through the cylindrical solid.
        await Assert.That(fit.Affected?.Answer == FormClearanceAnswer.Broken).IsTrue();
        await Assert.That(fit.Affected?.Least?.Distance < 0).IsTrue();
    }

    [Test]
    [Arguments(0, -.3, -.4)]
    [Arguments(1, .5, .3)]
    [Arguments(2, 0d, -5d)]
    public async Task Should_reach_one_millimetre_from_both_faces_at_the_inner_corner_of_an_L(int id, double x, double y)
    {
        var blank = Box(new(-10, -10, -5), 20, 20, 10);
        var notch = Box(new(0, 0, -6), 11, 11, 12);
        var body = Brep.Boolean(blank, notch, BrepBooleanOperation.Difference);
        var cage = WithPicks((id, new(x, y, 0)));
        // At (0,-5,0) the seam, the outer Y face and the two end planes
        // tie. Use the two authored inner faces to fix the kernel's edge foot.
        // The walk and the final measurement must still use the complete L.
        var options = new FormCircularPullOptions(1, [id]);
        if (id == 2)
        {
            var inside = Enumerable.Range(0, body.Faces.Length).Where(i =>
            {
                var points = body.GetFace(new(i)).Surface.ControlPoints.ToArray();
                return points.All(p => p.X == 0) || points.All(p => p.Y == 0);
            }).Select(i => new BrepFaceId(i)).ToImmutableArray();
            await Assert.That(inside.Length).IsEqualTo(2);
            options = options with { Faces = inside };
            var meeting = FormTargetPull.PrepareBody(body, inside).Start(cage.Controls[id], 1);
            await Near(meeting.Foot ?? throw new InvalidOperationException("Expected the inner edge."), default);
            await Near(meeting.Start?.Point ?? throw new InvalidOperationException("Missing walk."), new(0, 1, 0));
        }

        var edit = Apply(body, cage, options);
        var to = edit.Cage.Controls[id];
        await Near(to, new(1, 1, 0));
        await CheckDistance(edit, 1);
        await Assert.That(edit.LargestMove).IsEqualTo(double.Hypot(1 - x, 1 - y)).Within(1e-6);
        await Assert.That(edit.Plan?.Landings.Single().Index ?? -1).IsEqualTo(id);
        await Assert.That(cage.Controls[id]).IsEqualTo(new Point3d(x, y, 0));
    }

    [Test]
    public async Task Should_keep_a_point_on_its_side_of_a_sheet_and_allow_a_shorter_offset_in_the_fold()
    {
        var flat = Sheet(false);
        var both = Apply(flat, WithPicks((0, new(5, -3, 10)), (1, new(4, 3, 12))), new(1, [0, 1]));
        await Near(both.Cage.Controls[0], new(5, -1, 10));
        await Near(both.Cage.Controls[1], new(4, 1, 12));
        await CheckDistance(both, 1);

        // y=0 and y=1 are joined at x=10. The unrestricted offset walk
        // finds y=3, a real 2 mm station but on the wrong side of the U.
        var fold = Sheet(true);
        Point3d between = new(3, .25, 10);
        var net = WithPicks((0, between), (1, new(3, -3, 10)));
        var target = FormTargetPull.PrepareBody(fold);
        var start = target.Start(between, 2).Start ?? throw new InvalidOperationException("Expected the near wall.");
        var walk = FormTargetPull.Land([start], 2, target.LandingTolerance, target.Measure).Single();
        var hit = walk.Point ?? throw new InvalidOperationException("Expected a measured station across the fold.");
        await Near(hit, new(3, 3, 10));
        await Assert.That(target.Crosses(between, hit)).IsTrue();

        var mixed = Apply(fold, net, new(2, [0, 1]));
        await Partial(mixed, net, FormCircularPullSkip.AcrossSheet, new(3, -2, 10));
        await CheckDistance(mixed, 2);
        await Refused(fold, net, new(2, [0]), FormCircularPullSkip.AcrossSheet);
        var room = Apply(fold, net, new(.4, [0]));
        await Near(room.Cage.Controls[0], new(3, .4, 10));
        await CheckDistance(room, .4);
        await Assert.That(() => FormTargetPull.TryApplyPull(fold, net, new(-1, [0]), null, out _))
            .Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_refuse_the_path_through_the_thin_shelf_even_when_the_far_side_measures_exactly()
    {
        var floor = Box(new(-20, -20, -5), 40, 40, 5);
        var upright = Box(new(-20, -20, 0), 5, 40, 2.2);
        var shelf = Box(new(-20, -20, 2), 40, 40, .2);
        var body = Join(Join(floor, upright), shelf);
        Point3d stuck = new(5, 0, .5);
        var net = WithPicks((0, stuck), (1, new(5, 5, 10)));
        var edit = Apply(body, net, new(5, [0, 1]));
        await Partial(edit, net, FormCircularPullSkip.OffsetUnreachable, new(5, 5, 7.2));
        await CheckDistance(edit, 5);
        await Assert.That(edit.LargestMove).IsEqualTo(2.8).Within(1e-6);
        await Refused(body, net, new(5, [0]), FormCircularPullSkip.OffsetUnreachable);
    }

    [Test]
    [Arguments(.04, 5d, 15d)]
    [Arguments(.1, 2d, 5d)]
    public async Task Should_stop_the_offset_walk_at_the_thin_wall_but_retain_the_ray_beside_it(
        double rise, double from, double wall)
    {
        // The left face at x=0 is the chosen crossing. For y=0 the
        // floor and the wall together leave at most this much headroom.
        var upright = Box(new(-5, -10, -5), 5, 20, 10);
        var floor = Box(new(0, -10, -5), 40, 20, 5);
        var rib = Box(new(wall, -2, 0), .2, 4, 5);
        var body = Join(Join(upright, floor), rib);
        var room = (.2 + rise * wall) / (1 + rise);
        await Assert.That(room).IsLessThan(1d);
        var net = WithPicks((0, new(from, 0, .2 + rise * from)), (1, new(from, 5, .2 + rise * from)));
        var edit = Apply(body, net, new(1, [0, 1], Direction: new(1, 0, rise)));
        var x = .8 / rise;
        await Partial(edit, net, FormCircularPullSkip.OffsetUnreachable, new(x, 5, 1), 1e-4);
        await Assert.That(edit.Cage.Controls[1].Z).IsEqualTo(1d).Within(1e-6);
        await Assert.That(edit.Cage.Controls[1].Y).IsEqualTo(5d);
        await CheckDistance(edit, 1);
        await Refused(body, net, new(1, [0], Direction: new(1, 0, rise)), FormCircularPullSkip.OffsetUnreachable);
    }

    private static FormAppliedPull Apply(Brep body, FormControlCage3d form, FormCircularPullOptions options) =>
        FormTargetPull.TryApplyPull(body, form, options, null, out var reply, correct: false)
            ? reply : throw new InvalidOperationException($"Expected a control placement, got {reply.Status}.");

    private static async Task Partial(FormAppliedPull edit, FormControlCage3d source, FormCircularPullSkip why,
        Point3d installed, double tolerance = 1e-6)
    {
        var plan = edit.Plan ?? throw new InvalidOperationException("Missing plan.");
        var fit = edit.Fit ?? throw new InvalidOperationException("Missing installed edit.");
        await Assert.That(plan.Skipped.Single()).IsEqualTo(new FormCircularPullRejection(0, why));
        await Assert.That(plan.Landings.Single().Index).IsEqualTo(1);
        await Assert.That(fit.Positions.Single().Index).IsEqualTo(1);
        await Assert.That(edit.Cage.Controls[0]).IsEqualTo(source.Controls[0]);
        await Near(edit.Cage.Controls[1], installed, tolerance);
        await Assert.That(edit.Cage.Controls[2..].SequenceEqual(source.Controls[2..])).IsTrue();
        await Assert.That(fit.Rounds).IsEqualTo(0);
    }

    private static async Task Refused(Brep body, FormControlCage3d cage, FormCircularPullOptions pick, FormCircularPullSkip why)
    {
        await Assert.That(FormTargetPull.TryApplyPull(body, cage, pick, null, out var reply, correct: false)).IsFalse();
        await Assert.That(reply.Status).IsEqualTo(FormPullApplyStatus.NoLanding);
        var plan = reply.Plan ?? throw new InvalidOperationException("A rejected walk must report its point.");
        await Assert.That(plan.Refusal).IsEqualTo(FormPullRefusal.NoLanding);
        await Assert.That(plan.Skipped.Single()).IsEqualTo(new FormCircularPullRejection(0, why));
        await Assert.That(reply.Cage == cage && reply.Fit is null && reply.Distance is null && reply.LargestMove == 0).IsTrue();
    }

    private static async Task CheckDistance(FormAppliedPull edit, double expected)
    {
        var gaps = edit.Distance ?? throw new InvalidOperationException("Expected a complete distance report.");
        await Assert.That(gaps.Minimum).IsEqualTo(expected).Within(1e-6);
        await Assert.That(gaps.Maximum).IsEqualTo(expected).Within(1e-6);
    }

    private static async Task Near(Point3d actual, Point3d expected, double tolerance = 1e-6) =>
        await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(tolerance);

    private static FormControlCage3d WithPicks(params (int Index, Point3d Start)[] picks)
    {
        var cage = Block(1);
        var stations = cage.Controls.ToArray();
        foreach (var (index, start) in picks)
            stations[index] = start;
        return new(stations, cage.Faces);
    }

    private static FormControlCage3d Block(double size) =>
        FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Box, new(new(size, size, size), (1, 1, 1)), out var cage)
            ? cage : throw new InvalidOperationException("A cube was expected.");

    private static Brep Box(Point3d corner, double x, double y, double z) =>
        BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(corner.X, corner.Y, corner.Z)), x, y, z);

    private static Brep Join(Brep a, Brep b) => Brep.Boolean(a, b, BrepBooleanOperation.Union);

    private static Brep Sheet(bool folded)
    {
        Point3d[] controls = folded
            ? [new(0, 0, 0), new(0, 0, 20), new(10, 0, 0), new(10, 0, 20),
               new(10, 1, 0), new(10, 1, 20), new(0, 1, 0), new(0, 1, 20)]
            : [new(0, 0, 0), new(0, 0, 20), new(10, 0, 0), new(10, 0, 20)];
        if (!folded)
            return BrepPrimitives.CreateSurfaceSheet(new BSplineSurface(1, 1, controls, [0, 0, 1, 1], [0, 0, 1, 1]));
        var profile = new BSplineSurface(1, 1, controls, [0, 0, 1, 2, 3, 3], [0, 0, 1, 1]);
        return BrepPrimitives.CreateSplineSheetGrid(profile, [1, 2], []);
    }
}
