// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// SolidCraft crates/feature-cell-grid/src/route.rs::plate_outline_of_a_plain_plate_is_its_top
// and plate_outline_of_a_recessed_plate_fills_the_recess, SolidCore prism/tests.rs::a_drilled_plate_has_the_hole_in_its_outline_and_the_bore_as_a_wall.

namespace TedToolkit.Geometry.Tests;

internal sealed class LivingHingePlateParityTests
{
    private static Brep Plate() => BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(0, 0, -2)), 40, 20, 2);

    [Test]
    public async Task Should_read_top_and_bottom_levels_in_the_hinge_sketch()
    {
        var body = Plate();
        var plate = body.ReadLivingHingePlate(Frame3d.Identity);
        await Assert.That(plate.Faces.Length).IsEqualTo(2);
        await Assert.That(plate.Walls).IsEqualTo(4);
        await Assert.That(plate.Other).IsEqualTo(0);
        await Assert.That(plate.Tolerance).IsEqualTo(Math.Sqrt(2004) * 1e-6).Within(1e-16);
        var top = plate.Faces.Single(f => f.Up);
        var bottom = plate.Faces.Single(f => !f.Up);
        await Assert.That(top.InPlane).IsTrue();
        await Assert.That(top.Level).IsEqualTo(0d).Within(1e-12);
        await Assert.That(bottom.InPlane).IsFalse();
        await Assert.That(bottom.Level).IsEqualTo(-2d).Within(1e-12);
        await Assert.That(plate.Regions.Length).IsEqualTo(1);
        await Assert.That(plate.Regions[0].Holes.IsEmpty).IsTrue();
        await Assert.That(plate.Regions[0].GetSignedArea().Value).IsEqualTo(800d).Within(1e-6);
        var edge = body.ReadLivingHingePlate(Frame3d.Identity.Rotate(new(1, 0, 0), Math.PI / 2));
        await Assert.That(edge.Faces.Count(f => f.Up)).IsEqualTo(1);
        await Assert.That(edge.Regions.Length).IsEqualTo(1);
        await Assert.That(edge.Regions[0].GetSignedArea().Value).IsEqualTo(80d).Within(1e-6);
    }

    [Test]
    public async Task Should_fill_the_blind_recess_from_its_outward_floor()
    {
        var tool = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(10, 5, -1)), 20, 10, 2);
        var pocket = Brep.Boolean(Plate(), tool, BrepBooleanOperation.Difference);
        var result = pocket.ReadLivingHingePlate(Frame3d.Identity);
        var upward = result.Faces.Where(f => f.Up).OrderBy(face => face.Level).ToArray();
        await Assert.That(upward.Length).IsEqualTo(2);
        await Assert.That(upward.Count(f => f.InPlane)).IsEqualTo(1);
        await Assert.That(upward[0].Level).IsEqualTo(-1d).Within(1e-12);
        await Assert.That(upward[0].Regions.Single().GetSignedArea().Value).IsEqualTo(200d).Within(1e-6);
        await Assert.That(upward[1].Regions.Single().Holes.Length).IsEqualTo(1);
        await Assert.That(result.Walls).IsEqualTo(8);
        await Assert.That(result.Other).IsEqualTo(0);
        await Assert.That(result.Regions.Length).IsEqualTo(1);
        await Assert.That(result.Regions[0].Holes.IsEmpty).IsTrue();
        await Assert.That(result.Regions[0].GetSignedArea().Value).IsEqualTo(800d).Within(1e-6);
    }

    [Test]
    public async Task Should_keep_a_through_bore_as_an_opening_and_classify_its_wall()
    {
        var frame = Frame3d.Identity;
        var outer = new PlanarProfileLoop([
            new ProfileLine(new(0, 0), new(20, 0)), new ProfileLine(new(20, 0), new(20, 20)),
            new ProfileLine(new(20, 20), new(0, 20)), new ProfileLine(new(0, 20), new(0, 0))]);
        var hole = new PlanarProfileLoop([new ProfileArc(new(10, 10), 6, 0, -Math.PI),
            new ProfileArc(new(10, 10), 6, -Math.PI, -Math.PI)]);
        var body = BrepPrimitives.CreateProfilePrism(new(outer, [hole]), frame, 0, 10);
        var view = body.ReadLivingHingePlate(frame);
        await Assert.That(view.Other).IsEqualTo(0);
        await Assert.That(view.Walls).IsGreaterThanOrEqualTo(5);
        var top = view.Faces.Single(f => f.Up);
        await Assert.That(top.Level).IsEqualTo(10d).Within(1e-12);
        var footprint = view.Regions.Single();
        await Assert.That(footprint.Holes.Length).IsEqualTo(1);
        await Assert.That(footprint.GetSignedArea().Value).IsEqualTo(400 - 36 * Math.PI).Within(1e-8);
        await Assert.That(LivingHingePattern.MeetsPlate([hole], [footprint.Outer, .. footprint.Holes])).IsFalse();
    }

    [Test]
    public async Task Should_preserve_the_level_band_and_report_an_empty_oblique_view()
    {
        var body = Plate();
        var tolerance = body.ReadLivingHingePlate(Frame3d.Identity).Tolerance;
        var near = body.ReadLivingHingePlate(Frame3d.Identity.Translate(new(0, 0, tolerance)));
        await Assert.That(near.Faces.Single(f => f.Up).InPlane).IsTrue();
        var far = body.ReadLivingHingePlate(Frame3d.Identity.Translate(new(0, 0, Math.BitIncrement(tolerance))));
        await Assert.That(far.Faces.Single(f => f.Up).InPlane).IsFalse();
        var diagonal = Frame3d.Identity.Rotate(new(0, 1, 0), Math.PI / 4);
        var read = body.ReadLivingHingePlate(diagonal);
        await Assert.That(read.Regions.IsEmpty).IsTrue();
        await Assert.That(read.Faces.IsEmpty).IsTrue();
        await Assert.That(read.Walls).IsEqualTo(2);
        await Assert.That(read.Other).IsEqualTo(4);
    }

    [Test]
    public async Task Should_refuse_a_body_without_scale_and_observe_pre_cancellation()
    {
        var shifted = Frame3d.Identity.Rotate(new(0, 1, 0), Math.PI / 4).Translate(new(double.NaN, 0, 0));
        await Assert.That(() => Plate().ReadLivingHingePlate(shifted)).Throws<ArgumentException>();
        var empty = new Brep([], [], [], [], [], []);
        await Assert.That(() => empty.ReadLivingHingePlate(Frame3d.Identity)).Throws<InvalidOperationException>();
        await Assert.That(() => Plate().ReadLivingHingePlate(Frame3d.Identity, new(true))).Throws<OperationCanceledException>();
    }
}
