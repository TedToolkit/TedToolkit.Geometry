// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts TestSmOrderCurves in tests/SM_API_test/src/TestSmCurves.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry.Tests.CurveLoopsTests;

internal sealed class OrderTests
{
    [Test]
    public async Task Should_order_the_four_edges_of_the_rectangle()
    {
        await Assert.That(PlanarGeometry.TryCreateRectangle(default, 10, 6, out var edges)).IsTrue();
        await Assert.That(edges.Length).IsEqualTo(4);
        var curves = Array.ConvertAll(edges, edge => edge.ToBSplineCurve());

        await Assert.That(CurveLoops.TryOrder(curves, out var ordering)).IsTrue();
        await Assert.That(ordering!.Curves.Length).IsEqualTo(4);
    }
}
