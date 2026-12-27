// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-forms/src/form_clearance/tests.rs:158,184,422 and
// round.rs::Round::{of,reach,nearest} on a tapered generator.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormProofTargetParityTests
{
    [Test]
    public async Task Should_separate_at_the_round_end_where_the_net_overlaps_the_plane_of_the_disk()
    {
        var rod = BrepPrimitives.CreateCylinder(Frame3d.Identity, 25, 40);
        var stations = Panel(60, (u, v) => new(26, u, 40 + v));
        var outside = Ask(rod, stations, 1);
        await Assert.That(outside.Answer).IsEqualTo(FormClearanceAnswer.Kept);
        await Assert.That(outside.Cells).IsLessThan(3000);
        await Assert.That(outside.Least?.Distance ?? 0).IsEqualTo(1d).Within(.002);

        var closer = Ask(rod, Panel(60, (u, v) => new(25.5, u, 40 + v)), 1);
        await Assert.That(closer.Answer).IsEqualTo(FormClearanceAnswer.Broken);
        await Assert.That(closer.Least?.Distance ?? 0).IsEqualTo(.5).Within(.002);
    }

    [Test]
    [Arguments(1d)]
    [Arguments(0d)]
    public async Task Should_distinguish_the_concentric_tube_from_its_coarser_copy_by_the_limit_radius(double offset)
    {
        var rod = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(0, 0, -50)), 25, 100);
        var radius = 25 + offset;
        var fine = Ask(rod, Tube(24, radius), offset);
        await Assert.That(fine.Answer).IsEqualTo(FormClearanceAnswer.Kept);
        var coarse = Ask(rod, Tube(10, radius), offset);
        await Assert.That(coarse.Answer).IsEqualTo(FormClearanceAnswer.Broken);
        var witness = coarse.Least ?? throw new InvalidOperationException("A failing station is required.");
        var angle = Math.Tau / 10;
        var scale = (2 + Math.Cos(angle)) / 3;
        var mid = radius * (23 * Math.Cos(angle / 2) + Math.Cos(1.5 * angle)) / (24 * scale);
        await Assert.That(witness.Distance).IsEqualTo(mid - 25).Within(.002);
        await Assert.That(double.Hypot(witness.Point.X, witness.Point.Y) - 25).IsEqualTo(witness.Distance).Within(1e-6);
    }

    [Test]
    public async Task Should_use_the_sloping_generator_and_the_actual_round_trim_on_both_ends()
    {
        // At z=5 on a 25→15 frustum of height 10 the +X generator
        // satisfies x + z = 25. The normal through (20,0,5) is (1,0,1)/√2.
        var body = BrepPrimitives.CreateCone(Frame3d.Identity, 25, 15, 10);
        foreach (var distance in new[] { 1d, .99 })
        {
            var by = distance / Math.Sqrt(2);
            var panel = Panel(4, (u, v) => new(20 + by - v, u, 5 + by + v));
            var found = Ask(body, panel, 1);
            await Assert.That(found.Answer).IsEqualTo(distance == 1 ? FormClearanceAnswer.Kept : FormClearanceAnswer.Broken);
            await Assert.That(found.Least?.Distance ?? 0).IsEqualTo(distance).Within(.002);
        }
        foreach (var z in new[] { -1d, 11d })
        {
            var above = Ask(body, Panel(4, (u, v) => new(u, v, z)), 1);
            await Assert.That(above.Answer).IsEqualTo(FormClearanceAnswer.Kept);
            await Assert.That(above.Least?.Distance ?? 0).IsEqualTo(1d).Within(1e-9);
        }
    }

    [Test]
    public async Task Should_decline_a_sector_before_measuring_and_honor_the_cell_budget_after_chart_validation()
    {
        var panel = Panel(6, (u, v) => new(u, v, 41));
        var sector = BrepPrimitives.CreateCylinder(Frame3d.Identity, 25, 40, 0, 120);
        var looks = 3000;
        var cut = FormTargetPull.CheckClearance(sector, panel, [5], 1, .005, ref looks);
        await Assert.That(cut.Reason == FormClearanceReason.TargetSurface).IsTrue();
        await Assert.That(cut.Least).IsNull();
        await Assert.That(looks).IsEqualTo(3000);
        var rod = BrepPrimitives.CreateCylinder(Frame3d.Identity, 25, 40);
        var none = 0;
        var blind = FormTargetPull.CheckClearance(rod, panel, [5], 1, .005, ref none);
        await Assert.That(blind.Reason == FormClearanceReason.WorkLimit).IsTrue();
        await Assert.That(blind.Least).IsNull();
        await Assert.That(none).IsEqualTo(0);
    }

    private static FormPullClearance Ask(Brep target, FormControlCage3d cage, double offset)
    {
        var looks = FormTargetPull.MaximumClearanceLooks;
        return FormTargetPull.CheckClearance(target, cage, Enumerable.Range(0, cage.Faces.Length).ToArray(),
            offset, .005, ref looks);
    }

    private static FormControlCage3d Panel(double size, Func<double, double, Point3d> place)
    {
        if (!FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Plane, new(new(size, size, 1), (4, 4, 1)), out var cage))
            throw new InvalidOperationException("Expected a four-span panel.");
        var net = cage.Controls.ToArray();
        for (var i = 0; i < net.Length; i++)
            net[i] = place(net[i].X, net[i].Y);
        return new(net, cage.Faces);
    }

    private static FormControlCage3d Tube(int rows, double radius)
    {
        var step = Math.Tau / rows;
        var k = (4 + 2 * Math.Cos(step)) / 6;
        var points = new Point3d[9 * rows];
        var faces = new CageQuad[8 * rows];
        for (var j = 0; j <= 8; j++)
        for (var i = 0; i < rows; i++)
        {
            var id = j * rows + i;
            var next = j * rows + (i + 1) % rows;
            var (sin, cos) = Math.SinCos(step * i);
            points[id] = new(radius / k * cos, radius / k * sin, 96 * (j / 8d - .5));
            if (j < 8)
                faces[id] = new(id, next, next + rows, id + rows);
        }
        return new(points, faces);
    }
}
