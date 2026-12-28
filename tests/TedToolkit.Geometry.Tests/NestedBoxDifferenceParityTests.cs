// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Extends mass/integrator/properties.rs::a_shelled_box_is_measured_in_one_pass_square_or_turned.

namespace TedToolkit.Geometry.Tests;

internal sealed class NestedBoxDifferenceParityTests
{
    [Test]
    public async Task Should_place_the_inner_boundary_after_the_outer_and_reverse_only_the_cut_material()
    {
        var frame = Frame3d.Identity.Translate(new(-18, 24, 10));
        var stock = BrepPrimitives.CreateBox(frame, 10, 12, 14);
        var tool = BrepPrimitives.CreateBox(frame.Translate(new(1, 2, 3)), 2, 3, 4);
        var body = Brep.Boolean(stock, tool, BrepBooleanOperation.Difference);
        // The general stitcher publishes the connected walk from face zero.
        await CheckWall(stock, tool, body, [0, 2, 5, 3, 4, 1]);

        var measured = body.TryGetMassProperties(1, default, out var mass, 1e-8);
        await Assert.That(measured).IsTrue();
        const double remaining = 1680 - 24;
        await Assert.That(mass.Volume).IsEqualTo(remaining).Within(1e-8);
        await Assert.That(mass.Centroid.X).IsEqualTo((-13 * 1680 + 16 * 24) / remaining).Within(1e-8);
        await Assert.That(mass.Centroid.Y).IsEqualTo((30 * 1680 - 27.5 * 24) / remaining).Within(1e-8);
        await Assert.That(mass.Centroid.Z).IsEqualTo((17 * 1680 - 15 * 24) / remaining).Within(1e-8);
    }

    [Test]
    public async Task Should_keep_the_selected_face_order_when_the_thin_walls_require_a_containment_proof()
    {
        var frame = Frame3d.Identity.Translate(new(-30, -35, 10));
        var stock = BrepPrimitives.CreateBox(frame, 200, 400, 300);
        var tool = BrepPrimitives.CreateBox(frame.Translate(new(.5, .5, .5)), 199, 399, 299);
        var body = Brep.Boolean(stock, tool, BrepBooleanOperation.Difference);
        await CheckWall(stock, tool, body, [0, 1, 2, 3, 4, 5]);
        const double remaining = 200d * 400 * 300 - 199d * 399 * 299;
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(remaining).Within(1e-6 * remaining);
    }

    private static async Task CheckWall(Brep stock, Brep tool, Brep body, int[] order)
    {
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 1));
        await Assert.That(body.CheckTopology()).IsEmpty();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        var outer = body.GetRegion(new(1)).Shells[0];
        var cavity = body.GetRegion(new(1)).Shells[1];
        var voidShell = body.GetRegion(new(2)).Shells[0];
        await Assert.That(body.GetRegion(new(2)).IsVoid).IsTrue();
        await Assert.That(body.ClassifyShellContainment(cavity, outer)).IsEqualTo(BrepShellContainment.DirectlyInside);
        var cavitySides = body.GetShell(cavity).Faces.ToArray();
        var voidSides = body.GetShell(voidShell).Faces.ToArray();
        var outerSides = body.GetShell(outer).Faces.ToArray();
        var stockSides = stock.GetShell(stock.GetRegion(new(1)).Shells[0]).Faces.ToArray();
        var toolSides = tool.GetShell(tool.GetRegion(new(1)).Shells[0]).Faces.ToArray();
        await Assert.That(outerSides.SequenceEqual(order.Select(index => stockSides[index]))).IsTrue();
        await Assert.That(cavitySides.Length).IsEqualTo(toolSides.Length);
        for (var i = 0; i < cavitySides.Length; i++)
        {
            var use = cavitySides[i];
            var cutterSide = toolSides[order[i]];
            var expected = new BrepFaceUse(new(stockSides.Length + cutterSide.Face.Index), !cutterSide.IsReversed);
            await Assert.That(use).IsEqualTo(expected);
            await Assert.That(voidSides[i]).IsEqualTo(use with { IsReversed = !use.IsReversed });
        }
    }

    [Test]
    public async Task Should_leave_an_open_pocket_when_the_tool_breaks_through_one_cap()
    {
        var stock = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 12, 14);
        var tool = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(1, 2, 3)), 2, 3, 15);
        var pocket = Brep.Boolean(stock, tool, BrepBooleanOperation.Difference);
        await Assert.That(pocket.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(pocket.CheckTopology()).IsEmpty();
        await Assert.That(pocket.GetVolume(1e-8)).IsEqualTo(1680d - 2 * 3 * 11).Within(1e-7);
    }
}
