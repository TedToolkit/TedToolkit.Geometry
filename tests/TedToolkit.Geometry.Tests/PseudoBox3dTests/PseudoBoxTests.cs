// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Mirrors my_test_pseudobox from tests/prog_test/src/smCurveTest.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry.Tests.PseudoBox3dTests;

internal sealed class PseudoBoxTests
{
    private static double[] Describe(Point3d point) => [point.X, point.Y, point.Z];

    private static double[] Describe(Vector3d vector) => [vector.X, vector.Y, vector.Z];

    private static double[] Describe(ParameterInterval interval) => [interval.Min, interval.Max];

    private static double[] Describe(Bounds3d box) => [.. Describe(box.Min), .. Describe(box.Max)];

    private static double[] Describe(PseudoBox3d box) =>
    [
        .. Describe(box.GetBasis(0)), .. Describe(box.GetBasis(1)), .. Describe(box.GetBasis(2)),
        .. Describe(box.GetInterval(0)), .. Describe(box.GetInterval(1)), .. Describe(box.GetInterval(2)),
    ];
}
