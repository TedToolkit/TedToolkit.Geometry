// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts TestSmCreateRectangle and TestSmCreateRegularPolygon, USD BRep v1.0.2.

namespace TedToolkit.Geometry.Tests.PlanarGeometryTests;

internal sealed class OutlineTests
{
    [Test]
    public async Task Should_create_a_rectangle_and_discard_failed_constructions()
    {
        await Assert.That(PlanarGeometry.TryCreateRectangle(default, 10, 6, out var rectangle)).IsTrue();
        await Assert.That(rectangle.Length).IsEqualTo(4);

        await Assert.That(PlanarGeometry.TryCreateRectangle(new(0, 1e10, 0), 10, 1e-9, out var collapsed)).IsFalse();
        await Assert.That(collapsed.Length).IsEqualTo(0);
        await Assert.That(rectangle.Length).IsEqualTo(4);

        await Assert.That(PlanarGeometry.TryCreateRectangle(default, double.NaN, 6, out var nan)).IsFalse();
        await Assert.That(PlanarGeometry.TryCreateRectangle(default, 10, double.PositiveInfinity, out var infinite)).IsFalse();
        await Assert.That(nan.Length).IsEqualTo(0);
        await Assert.That(infinite.Length).IsEqualTo(0);
        await Assert.That(rectangle.Length).IsEqualTo(4);
    }

    [Test]
    public async Task Should_create_a_regular_polygon_and_discard_failed_constructions()
    {
        await Assert.That(PlanarGeometry.TryCreateRegularPolygon(default, 6, 5, out var polygon)).IsTrue();
        await Assert.That(polygon.Length).IsEqualTo(6);

        await Assert.That(PlanarGeometry.TryCreateRegularPolygon(new(1e10, 1e10, 0), 5, 1.5e-6, out var collapsed)).IsFalse();
        await Assert.That(collapsed.Length).IsEqualTo(0);
        await Assert.That(polygon.Length).IsEqualTo(6);

        await Assert.That(PlanarGeometry.TryCreateRegularPolygon(default, 6, double.NaN, out var nan)).IsFalse();
        await Assert.That(PlanarGeometry.TryCreateRegularPolygon(default, 6, double.PositiveInfinity, out var infinite)).IsFalse();
        await Assert.That(nan.Length).IsEqualTo(0);
        await Assert.That(infinite.Length).IsEqualTo(0);
        await Assert.That(polygon.Length).IsEqualTo(6);
    }
}
