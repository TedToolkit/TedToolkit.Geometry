// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Replays feature-frames/tests/frame_joint_plate.rs::k_joint_one_plate through
// thin_gaps_are_listed_not_packed and refusals_name_the_recipe.

namespace TedToolkit.Geometry.Tests;

internal sealed class JointPlateRecipeTests
{
    private static readonly LineSegment3d Chord = new(new(-500, 0, 0), new(500, 0, 0));
    private static readonly LineSegment3d[] Braced =
    [
        Chord,
        new(default, new(300, 300, 0)),
        new(default, new(-300, 300, 0)),
    ];

    private static JointPlateJoint K() => JointPlateLayout.CreateJoint(Frame3d.Identity, Braced);

    private static JointPlateMeasurement Body(double start, double end, double low, double high) =>
        new(new Bounds3d(new(start, -50, low), new(end, 50, high)), 100, high - low, 10, 260);

    private static JointPlateMeasurement[] Measured(double low, double high) =>
        [Body(-500, 500, -100, 0), Body(0, 400, low, high), Body(0, 400, low, high)];

    private static JointPlateMember[] Members(JointPlateJoint joint) => [.. joint.Axes.Select(a =>
        JointPlateMember.Unmeasured(a.Direction, 0, 100, 80, a.Through, 0, 260))];

    private static async Task CheckSlab(JointPlateSlab slab, double z, double from, double to)
    {
        await Assert.That(slab.Plane.Origin.TryGetDistance(new(0, 0, z), out var delta)).IsTrue();
        await Assert.That(delta.Value).IsLessThan(1e-9);
        await Assert.That(slab.Plane.XAxis).IsEqualTo(Frame3d.Identity.XAxis);
        await Assert.That(slab.Plane.YAxis).IsEqualTo(Frame3d.Identity.YAxis);
        await Assert.That(slab.From).IsEqualTo(from);
        await Assert.That(slab.To).IsEqualTo(to);
    }

    [Test]
    public async Task Should_lay_one_plain_plate_over_a_flush_K_joint()
    {
        var layout = JointPlateLayout.CreateLayout(K(), Measured(-100, 0), new(10));
        await Assert.That(layout.Plates.Length).IsEqualTo(1);
        var plate = layout.Plates[0];
        await CheckSlab(plate, 0, 0, 10);
        await Assert.That(plate.Region.Holes.IsDefaultOrEmpty).IsTrue();
        await Assert.That(Math.Abs(plate.Region.GetSignedArea().Value - 103792.8066)).IsLessThan(1e-3);
        await Assert.That(layout.Packers.Length).IsEqualTo(0);
        await Assert.That(layout.ArcRefused).IsFalse();
        await Assert.That(layout.CutbackLimited).IsFalse();
        await Assert.That(layout.Short.Length).IsEqualTo(0);
        await Assert.That(layout.Bare.Length).IsEqualTo(0);
        await Assert.That(layout.Reaches.SequenceEqual([260d, 260, 260])).IsTrue();
    }

    [Test]
    public async Task Should_give_the_first_of_two_equal_gaps_the_shared_diamond_without_packing_it_twice()
    {
        var joint = K();
        var layout = JointPlateLayout.CreateLayout(joint, Measured(-90, -10), new(10));
        await Assert.That(layout.Plates.Length).IsEqualTo(1);
        await CheckSlab(layout.Plates[0], 0, 0, 10);
        await Assert.That(layout.Packers.Length).IsEqualTo(2);
        var members = Members(joint);
        var boundary = JointPlateLayout.CreateOutline(members).Boundary;
        for (var i = 1; i <= 2; i++)
        {
            var (member, slab) = layout.Packers[i - 1];
            await Assert.That(member).IsEqualTo(i);
            await CheckSlab(slab, 0, -10, 0);
            var pieces = JointPlateLayout.GetPackerRegion(members, i, [0, 10, 10], boundary);
            var area = pieces.Sum(piece => piece.GetSignedArea().Value);
            await Assert.That(Math.Abs(slab.Region.GetSignedArea().Value - area)).IsLessThan(1e-3);
        }

        var band = JointPlateLayout.GetPackerRegion(members, 1, [0, 10, 20], boundary);
        var first = layout.Packers[0].Slab.Region;
        var later = layout.Packers[1].Slab.Region;
        var a = first.GetSignedArea().Value;
        var b = later.GetSignedArea().Value;
        await Assert.That(Math.Abs(a - band.Sum(piece => piece.GetSignedArea().Value))).IsLessThan(1e-3);
        await Assert.That(b).IsLessThan(a - 1);
        var union = PlanarProfileBoolean.Combine([first], [later], PlanarBooleanOperation.Union, 1e-7);
        await Assert.That(Math.Abs(union.Sum(piece => piece.GetSignedArea().Value) - (a + b))).IsLessThan(1e-3);
    }

    [Test]
    public async Task Should_merge_the_three_touching_packer_pieces_around_the_T_branch()
    {
        var joint = JointPlateLayout.CreateJoint(Frame3d.Identity, [Chord, new(default, new(0, 300, 0))]);
        var measured = new[] { Body(-500, 500, -90, -10), Body(0, 400, -100, 0) };
        var layout = JointPlateLayout.CreateLayout(joint, measured, new(10));
        var members = Members(joint);
        var boundary = JointPlateLayout.CreateOutline(members).Boundary;
        var pieces = JointPlateLayout.GetPackerRegion(members, 0, [10, 0], boundary);
        await Assert.That(pieces.Length).IsEqualTo(3);
        await Assert.That(layout.Packers.Length).IsEqualTo(1);
        var (member, slab) = layout.Packers[0];
        await Assert.That(member).IsEqualTo(0);
        await CheckSlab(slab, 0, -10, 0);
        var expected = 52000 - 2 * (260d / 310) * 5000 - 5000;
        await Assert.That(Math.Abs(slab.Region.GetSignedArea().Value - expected)).IsLessThan(1e-3);
    }

    [Test]
    public async Task Should_place_the_far_plate_on_the_bottom_but_extrude_both_sets_of_packers_on_the_joint_plane()
    {
        var measured = Measured(-90, -10);
        var both = JointPlateLayout.CreateLayout(K(), measured, new(10, BothSides: true));
        await Assert.That(both.Plates.Length).IsEqualTo(2);
        await CheckSlab(both.Plates[0], 0, 0, 10);
        await CheckSlab(both.Plates[1], -100, -10, 0);
        await Assert.That(both.Packers.Select(p => p.Member).SequenceEqual([1, 2])).IsTrue();
        await Assert.That(both.FarPackers.Select(p => p.Member).SequenceEqual([1, 2])).IsTrue();
        for (var i = 0; i < 2; i++)
        {
            var near = both.Packers[i].Slab;
            var far = both.FarPackers[i].Slab;
            await CheckSlab(near, 0, -10, 0);
            await CheckSlab(far, 0, -100, -90);
            await Assert.That(far.Region.Outer.Segments.SequenceEqual(near.Region.Outer.Segments)).IsTrue();
            await Assert.That(far.Region.Holes.IsDefaultOrEmpty).IsTrue();
            await Assert.That(near.Region.Holes.IsDefaultOrEmpty).IsTrue();
        }
        await Assert.That(both.Thin.Length).IsEqualTo(0);
        await Assert.That(both.FarThin.Length).IsEqualTo(0);
        var single = JointPlateLayout.CreateLayout(K(), measured, new(10));
        await Assert.That(single.FarPackers.Length).IsEqualTo(0);
        await Assert.That(single.FarThin.Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_report_thin_gaps_by_member_and_ignore_bound_noise_on_the_flush_face()
    {
        var measured = Measured(-99.8, -.3);
        measured[2] = Body(0, 400, -99.8, -1e-9);
        var both = JointPlateLayout.CreateLayout(K(), measured, new(10, BothSides: true));
        await Assert.That(both.Packers.Length).IsEqualTo(0);
        await Assert.That(both.FarPackers.Length).IsEqualTo(0);
        await Assert.That(both.Thin.Length).IsEqualTo(1);
        await Assert.That(both.Thin[0].Member).IsEqualTo(1);
        await Assert.That(Math.Abs(both.Thin[0].Gap - .3)).IsLessThan(1e-12);
        await Assert.That(both.FarThin.Select(t => t.Member).SequenceEqual([1, 2])).IsTrue();
        await Assert.That(Math.Abs(both.FarThin[0].Gap - .2)).IsLessThan(1e-12);

        var turned = Measured(-100, 0);
        turned[1] = turned[1] with { Bounds = new(new(0, -70, -100), new(400, 70, 0)) };
        await Assert.That(() => JointPlateLayout.CreateLayout(K(), turned, new(10))).Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_lift_both_plates_along_the_inclined_wall_normal_and_keep_the_packer_coordinates_local()
    {
        if (!Frame3d.TryCreate(new(5, 7, 11), new(1, 0, 0), new(0, .8, .6), out var wall))
            throw new InvalidOperationException("The wall needs orthonormal axes.");
        var lines = Braced.Select(line => new LineSegment3d(wall.ToWorld(line.Start), wall.ToWorld(line.End))).ToArray();
        var joint = JointPlateLayout.CreateJoint(wall, lines);
        var measured = Measured(-90, -10);
        measured[0] = Body(-500, 500, -95, 5);
        var both = JointPlateLayout.CreateLayout(joint, measured, new(10, BothSides: true));
        // The plate normal is (0, −.6, .8). The two plate seats are +5 and −95.
        await Near(both.Plates[0].Plane, new(5, 4, 15));
        await Near(both.Plates[1].Plane, new(5, 64, -65));
        await Assert.That(both.Packers.Length).IsEqualTo(2);
        await Assert.That(both.FarPackers.Length).IsEqualTo(2);
        foreach (var (_, slab) in both.Packers)
        {
            await Near(slab.Plane, wall.Origin);
            await Assert.That((slab.From, slab.To)).IsEqualTo((-10d, 5d));
        }
        foreach (var (_, slab) in both.FarPackers)
        {
            await Near(slab.Plane, wall.Origin);
            await Assert.That((slab.From, slab.To)).IsEqualTo((-95d, -90d));
        }

        async Task Near(Frame3d plane, Point3d origin)
        {
            await Assert.That(plane.Origin.TryGetDistance(origin, out var delta)).IsTrue();
            await Assert.That(delta.Value).IsLessThan(1e-9);
            await Assert.That(plane.XAxis).IsEqualTo(wall.XAxis);
            await Assert.That(plane.YAxis).IsEqualTo(wall.YAxis);
        }
    }

    [Test]
    public async Task Should_refuse_incomplete_measurements_invalid_fit_settings_and_nonfinite_bounds()
    {
        var joint = K();
        var measured = Measured(-100, 0);
        await Assert.That(() => JointPlateLayout.CreateLayout(joint, measured[..2], new(10))).Throws<ArgumentException>();
        await Assert.That(() => JointPlateLayout.CreateLayout(joint, measured, new(0))).Throws<ArgumentException>();
        await Assert.That(() => JointPlateLayout.CreateLayout(joint, measured, new(10, FitHoles: 2))).Throws<ArgumentException>();
        await Assert.That(() => JointPlateLayout.CreateLayout(joint, measured,
            new(10, Holes: new JointPlateHoleSpec(22, 30, 60, 30), FitHoles: 0))).Throws<ArgumentException>();
        await Assert.That(() => JointPlateLayout.CreateLayout(joint, Measured(double.NaN, 0), new(10)))
            .Throws<ArgumentException>();
        await Assert.That(() => JointPlateLayout.CreateJoint(Frame3d.Identity, [new(default, new(1, 0, 0))]))
            .Throws<ArgumentException>();
    }
}
