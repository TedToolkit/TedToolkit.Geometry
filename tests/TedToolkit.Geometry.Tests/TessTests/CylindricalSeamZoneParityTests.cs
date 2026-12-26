// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// SolidCraft #18783. Check the bounded STEP chart repair independently of the full clevis mesh.

using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class CylindricalSeamZoneParityTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_snap_only_a_second_endpoint_budget_proven_against_the_held_sample(bool upper)
    {
        var body = BrepPrimitives.CreateCylinder(Frame3d.Identity, 8.5, 44);
        var wall = body.GetFace(new(0));
        var support = wall.Surface;
        var chart = support.ActiveSurfaceBounds;
        var u = upper ? chart.U.Max : chart.U.Min;
        var sign = upper ? 1 : -1;
        var limit = SurfaceChartPoles.BoundedEndpointRoundoff(chart.U, 2);
        var seam = new Point2d(u, chart.V.Midpoint);
        var held = support.Evaluate(seam.X, seam.Y);
        var adjacent = new Point2d(u + sign * limit, seam.Y);
        var beyond = new Point2d(upper ? Math.BitIncrement(adjacent.X) : Math.BitDecrement(adjacent.X), seam.Y);

        await Assert.That(SurfaceChartPoles.ClampEndpointRoundoff(adjacent, chart)).IsEqualTo(adjacent);
        await Assert.That(BrepTessellator.TryMatchCylinderSeam(wall, adjacent, held, body.Tolerance, out var fixedUv)).IsTrue();
        await Assert.That(fixedUv).IsEqualTo(seam);
        await Assert.That(BrepTessellator.TryMatchCylinderSeam(wall, beyond, held, body.Tolerance, out _)).IsFalse();
        var moved = held.Along(new(0, 0, 1), 2 * body.Tolerance);
        await Assert.That(BrepTessellator.TryMatchCylinderSeam(wall, adjacent, moved, body.Tolerance, out _)).IsFalse();
        var offHeight = new Point2d(adjacent.X, Math.BitIncrement(chart.V.Max));
        await Assert.That(BrepTessellator.TryMatchCylinderSeam(wall, offHeight, held, body.Tolerance, out _)).IsFalse();
        var stale = wall.WithSurfaceLabel(new CylinderFaceLabel(Frame3d.Identity, 9));
        await Assert.That(BrepTessellator.TryMatchCylinderSeam(stale, adjacent, held, body.Tolerance, out _)).IsFalse();
    }
}
