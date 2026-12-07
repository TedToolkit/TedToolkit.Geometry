// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests.LineContactQueriesTests;

internal sealed class MeasureTests
{
    [Test]
    [Arguments("choose-nearer", 3d, 2d)]
    [Arguments("choose-tied", 2d, 2d)]
    [Arguments("choose-behind", null, 4d)]
    [Arguments("choose-ahead", 5d, null)]
    [Arguments("choose-miss", null, null)]
    public async Task Should_choose_the_native_signed_meeting(string key, double? ahead, double? behind)
    {
        var native = (await SolidCoreReference.ReadObservations("body_queries", "TEDTOOLKIT_BODY_QUERIES_REFERENCE"))[key];

        await Assert.That(LineContactQueries.ChooseSignedDistance(ahead, behind)).IsEqualTo(native is [var distance] ? distance : (double?)null);
    }

    [Test]
    [Arguments("across-normal", 1d, 3d, 0d, 3d)]
    [Arguments("across-on-surface", 0d, 3d, 4d, 0d)]
    [Arguments("across-threshold", 1e-12, 3d, 4d, 1e-12)]
    public async Task Should_project_displacement_or_measure_ordinary_distance_at_the_foot(string key, double height,
        double x, double y, double z)
    {
        var native = (await SolidCoreReference.ReadObservations("body_queries", "TEDTOOLKIT_BODY_QUERIES_REFERENCE"))[key];

        var measured = LineContactQueries.MeasureDistanceAcrossSurface(new(0, 0, height), default, new(x, y, z));

        await Assert.That(measured).IsEqualTo(native[0]).Within(1e-14);
    }
}
