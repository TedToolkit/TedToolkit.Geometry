// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the complete annular output and the limits of an axial meridian reduction.

namespace TedToolkit.Geometry.Tests;

internal sealed class CoaxialBoreParityTests
{
    [Test]
    [Arguments(0d)]
    [Arguments(3d)]
    public async Task Should_retain_the_sloping_wall_inside_the_crossing_station(double top)
    {
        var axis = Frame3d.Identity.Translate(new(-25, 6, 18));
        var stock = BrepPrimitives.CreateCone(axis, 17, top, 20);
        var bore = BrepPrimitives.CreateCylinder(axis.Translate(new(0, 0, -5)), 9, 30);
        var part = Brep.Boolean(stock, bore, BrepBooleanOperation.Difference);
        var height = 20 * 8 / (17 - top);
        var expected = Math.PI * height * (8 * 9 + 64d / 3);
        await Assert.That(part.IsManifoldSolid).IsTrue();
        await Assert.That(part.CheckTopology().Length).IsEqualTo(0);
        var faces = part.Faces.Length;
        await Assert.That(faces).IsEqualTo(3);
        var measured = part.TryGetMassProperties(1, default, out var mass, 1e-8);
        await Assert.That(measured).IsTrue();
        await Assert.That(mass.Volume).IsEqualTo(expected).Within(1e-6 * expected);
        await Assert.That(mass.Centroid.X).IsEqualTo(-25d).Within(1e-7);
        await Assert.That(mass.Centroid.Y).IsEqualTo(6d).Within(1e-7);
    }

    [Test]
    [Arguments(40, -5)]
    [Arguments(0, 25)]
    public async Task Should_leave_the_whole_stock_when_the_tool_is_clear_of_the_axis_or_the_axial_span(int x, int z)
    {
        var stock = BrepPrimitives.CreateCone(Frame3d.Identity, 17, 0, 20);
        var tool = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(x, 0, z)), 9, 30);
        var part = Brep.Boolean(stock, tool, BrepBooleanOperation.Difference);
        var expected = Math.PI * 17 * 17 * 20 / 3;
        var measured = part.TryGetMassProperties(1, default, out var mass, 1e-8);
        await Assert.That(measured).IsTrue();
        await Assert.That(mass.Volume).IsEqualTo(expected).Within(1e-6 * expected);
    }
}
