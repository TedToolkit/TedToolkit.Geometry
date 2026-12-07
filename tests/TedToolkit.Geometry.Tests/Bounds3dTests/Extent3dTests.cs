// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Mirrors my_test_extent3d from tests/prog_test/src/smCurveTest.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry.Tests.Bounds3dTests;

internal sealed class Extent3dTests
{
    private static double[] Describe(Point3d point) => [point.X, point.Y, point.Z];

    private static double[] Describe(Vector3d vector) => [vector.X, vector.Y, vector.Z];

    private static double[] Describe(ParameterInterval interval) => [interval.Min, interval.Max];

    private static double[] Describe(Bounds2d bounds) => [bounds.Min.X, bounds.Min.Y, bounds.Max.X, bounds.Max.Y];

    private static double[] Describe(Bounds3d bounds) => [.. Describe(bounds.Min), .. Describe(bounds.Max)];
}
