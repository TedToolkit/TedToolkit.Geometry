// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Affine observations for TestSmTransform, tests/SM_API_test/src/TestSmGeneral.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry.Tests.Transform3dTests;

internal sealed partial class SmTransformTests
{
    private static double[] Point(Point3d point) => [point.X, point.Y, point.Z];
    private static double[] Vector(Vector3d vector) => [vector.X, vector.Y, vector.Z];
    private static double Flag(bool value) => value ? 1.0 : 0.0;
}
