// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the backing slab cases in solidcore/src/blend/run_out.rs.

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class IsBlendBackingSlabPrismaticTests
{
    /// <summary>Checks the clip levels and normal against the three pinned box cases.</summary>
    [Test]
    public async Task Should_require_a_matching_normal_and_cap_levels()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var alongZ = Frame3d.Identity.Translate(new(0, 0, 10));
        await Assert.That(Frame3d.TryCreate(new(10, 0, 10), new(0, 1, 0), new(-1, 0, 1), out var askew)).IsTrue();

        await Assert.That(box.IsBlendBackingSlabPrismatic(alongZ, -10, 0)).IsTrue();
        await Assert.That(box.IsBlendBackingSlabPrismatic(askew, -10, 0)).IsFalse();
        await Assert.That(box.IsBlendBackingSlabPrismatic(alongZ.Translate(new(0, 0, 2)), -10, 0)).IsFalse();
    }

    /// <summary>Checks the pinned tilt factors at the same stored body tolerance.</summary>
    [Test]
    [Arguments(0.001, true)]
    [Arguments(50d, false)]
    public async Task Should_measure_wall_drift_using_the_body_tolerance(double tiltInZones, bool accepted)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var radians = Math.Asin(box.Tolerance * tiltInZones / 10);
        var tilted = box.Rotate(default, new(1, 0, 0), radians).WithTolerance(box.Tolerance);
        var alongZ = Frame3d.Identity.Translate(new(0, 0, 10));

        await Assert.That(tilted.IsBlendBackingSlabPrismatic(alongZ, -10, 0)).IsEqualTo(accepted);
    }

    /// <summary>Accepts a cylinder and a rational elliptical extrusion while refusing a tapered wall.</summary>
    [Test]
    public async Task Should_measure_analytic_and_ruled_walls_across_the_slab_direction()
    {
        var round = BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 10);
        var elliptical = round.Scale(new(1.5, 1, 1));
        var tapered = BrepPrimitives.CreateCone(Frame3d.Identity, 2, 1.5, 10);

        await Assert.That(round.IsBlendBackingSlabPrismatic(Frame3d.Identity, 0, 10)).IsTrue();
        await Assert.That(elliptical.IsBlendBackingSlabPrismatic(Frame3d.Identity, 0, 10)).IsTrue();
        await Assert.That(tapered.IsBlendBackingSlabPrismatic(Frame3d.Identity, 0, 10)).IsFalse();
    }

    /// <summary>Includes the retained offset form's certified deviation in the wall allowance.</summary>
    [Test]
    [Arguments(.25, true)]
    [Arguments(.75, false)]
    public async Task Should_charge_a_retained_offset_form_against_the_wall_budget(double boundInZones, bool accepted)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var faces = box.Faces.ToArray();
        var wall = Array.FindIndex(faces, face => Math.Abs(ChartNormal(face.NurbsForm).Z) < .5);
        var original = faces[wall];
        var surface = original.NurbsForm;
        var form = surface.ElevateDegreeU(3).ElevateDegreeV(3);
        var basis = surface.Transform(Transform3d.Identity.Translate(ChartNormal(surface).Scale(-1)));
        var offset = new OffsetFaceDefinition(basis, 1, boundInZones * box.Tolerance);
        await Assert.That(offset.CertifyForm(form)).IsTrue();
        faces[wall] = new BrepFace(form, original.Loops.ToArray(), original.FirstSideIsReversed,
            original.MassAttribute, original.ModeledDomain, offset).WithTolerance(original.Tolerance);
        var slab = new Brep(box.Vertices.ToArray(), box.Edges.ToArray(), box.Loops.ToArray(), faces,
            box.Shells.ToArray(), box.Regions.ToArray(), box.Tolerance);

        await Assert.That(slab.IsBlendBackingSlabPrismatic(Frame3d.Identity, 0, 10)).IsEqualTo(accepted);

        static Vector3d ChartNormal(BSplineSurface surface)
        {
            var (u0, u1) = surface.DomainU;
            var (v0, v1) = surface.DomainV;
            var (_, u, v) = surface.EvaluateWithDerivatives((u0 + u1) * .5, (v0 + v1) * .5);
            var cross = u.Cross(v);
            return cross.Divide(cross.Length);
        }
    }

    /// <summary>Refuses empty slabs and unusable level intervals and observes cancellation.</summary>
    [Test]
    public async Task Should_refuse_an_empty_or_invalid_specification_and_observe_cancellation()
    {
        var empty = new Brep([], [], [], [], [], []);
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);

        await Assert.That(empty.IsBlendBackingSlabPrismatic(Frame3d.Identity, 0, 10)).IsFalse();
        await Assert.That(box.IsBlendBackingSlabPrismatic(Frame3d.Identity, 10, 0)).IsFalse();
        await Assert.That(box.IsBlendBackingSlabPrismatic(Frame3d.Identity, 0, double.PositiveInfinity)).IsFalse();
        await Assert.That(() => box.IsBlendBackingSlabPrismatic(Frame3d.Identity, 0, 10, new(canceled: true)))
            .Throws<OperationCanceledException>();
    }
}
