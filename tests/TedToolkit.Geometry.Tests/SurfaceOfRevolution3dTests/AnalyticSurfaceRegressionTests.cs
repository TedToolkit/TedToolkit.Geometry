// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts my_test_analytic_surfaces from USD BRep v1.0.2.

using TedToolkit.Geometry.Tests.BSplineSurfaceTests;

namespace TedToolkit.Geometry.Tests.SurfaceOfRevolution3dTests;

internal sealed partial class AnalyticSurfaceRegressionTests
{
    private static async Task CheckPoint(Point3d actual, Point3d expected, string location)
    {
        var allowance = 1e-12 + 4e-15 * SurfacePointReference.Separation(expected, default);
        await Assert.That(SurfacePointReference.Separation(actual, expected)).IsLessThanOrEqualTo(allowance).Because(location);
    }
}
