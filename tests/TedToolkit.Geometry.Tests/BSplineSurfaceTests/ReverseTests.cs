// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Mirrors TestSmReverseUnclampedSurface in tests/SM_API_test/src/TestSmSurfaces.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class ReverseTests
{
    /// <summary>Checks all 49 original samples of the rational surface with an unclamped U axis.</summary>
    [Test]
    public async Task Should_trace_an_unclamped_surface_backwards_in_u()
    {
        var points = new Point3d[12];
        var weights = new double[points.Length];
        for (var i = 0; i < 4; i++)
            for (var j = 0; j < 3; j++)
            {
                var index = 3 * i + j;
                points[index] = new(i, j, (i + j) % 2);
                weights[index] = 1 + 0.1 * (i + 2 * j);
            }

        var surface = BSplineSurface.CreateUnclamped(2, 2, points, [0, 0, 0, 1.2, 2, 3, 4], [0, 0, 0, 1, 1, 1], weights);
        var reversed = surface.ReverseU();
        await Assert.That(surface.DomainU).IsEqualTo((0d, 2d));
        await Assert.That(reversed.DomainU).IsEqualTo((2d, 4d));
        await Assert.That(reversed.DomainV).IsEqualTo((0d, 1d));
        for (var i = 0; i <= 6; i++)
            for (var j = 0; j <= 6; j++)
            {
                var u = 2d * i / 6;
                var v = j / 6d;
                var before = surface.Evaluate(u, v);
                var after = reversed.Evaluate(4 - u, v);
                var difference = Math.Abs(after.X - before.X) + Math.Abs(after.Y - before.Y) + Math.Abs(after.Z - before.Z);
                await Assert.That(difference).IsLessThanOrEqualTo(1e-12);
            }
    }
}
