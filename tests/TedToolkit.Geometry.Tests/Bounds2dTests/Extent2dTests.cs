// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Mirrors my_test_extent2d from tests/prog_test/src/smCurveTest.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry.Tests.Bounds2dTests;

internal sealed class Extent2dTests
{
    private static double[] Describe(Point2d point) => [point.X, point.Y];

    private static double[] Describe(ParameterInterval interval) => [interval.Min, interval.Max];

    private static double[] Describe(Bounds2d bounds) => [.. Describe(bounds.Min), .. Describe(bounds.Max)];

    private static double[] Describe(Bounds3d bounds) =>
        [bounds.Min.X, bounds.Min.Y, bounds.Min.Z, bounds.Max.X, bounds.Max.Y, bounds.Max.Z];

    private static double[] Describe(IReadOnlyList<Bounds2d> intersections) =>
        [intersections.Count, .. intersections.SelectMany(Describe)];
}
