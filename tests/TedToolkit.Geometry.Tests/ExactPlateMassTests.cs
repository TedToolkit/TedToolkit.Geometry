// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays mass/integrator/properties.rs::a_plate_box_is_measured_exactly.

namespace TedToolkit.Geometry.Tests;

internal sealed class ExactPlateMassTests
{
    [Test]
    [Arguments(-30, -35, 10)]
    [Arguments(0, 0, 0)]
    public async Task Should_measure_an_affine_plate_exactly(double x, double y, double z)
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(x, y, z)), 100, 100, 2);
        var center = new Point3d(x + 50, y + 50, z + 1);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(20_800d);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(20_000d);
        await Assert.That(body.TryGetMassProperties(1, center, out var mass, 1e-8)).IsTrue();
        await Assert.That(mass.Volume).IsEqualTo(20_000d);
        await Assert.That(mass.SurfaceArea).IsEqualTo(20_800d);
    }
}
