// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests;

internal sealed class LinePlaneDeviationTests
{
    [Test]
    [Arguments(1d, 1d)]
    [Arguments(-1d, 1d)]
    [Arguments(1d, -1d)]
    public async Task Should_match_the_pinned_unsigned_projections_for_oblique_directions(double lineSign, double planeSign)
    {
        // geom/axial_section.rs::line_plane_deviation uses the oriented plane normal and then takes both magnitudes.
        var plane = new Plane3d(new(4, -2, 3), new(2 * planeSign, -3 * planeSign, 6 * planeSign));
        var line = new Line3d(new(5, 1, 1), new(lineSign, 2 * lineSign, 2 * lineSign));
        var found = line.TryGetPlaneDeviation(plane, out var result);

        await Assert.That(found).IsTrue();
        await Assert.That(result.Tilt).IsEqualTo(8d / 21).Within(1e-12);
        await Assert.That(result.OriginOffset).IsEqualTo(19d / 7).Within(1e-12);
    }

    [Test]
    [Arguments(0d, 1d, 0d, 0d)]
    [Arguments(5d, 1d, 0d, 5d)]
    [Arguments(7d, 0d, 1d, 7d)]
    public async Task Should_measure_contained_parallel_and_normal_lines(double height, double x, double z, double offset)
    {
        var line = new Line3d(new(0, 0, height), new(x, 0, z));
        var found = line.TryGetPlaneDeviation(new(default, new(0, 0, 1)), out var result);

        await Assert.That(found).IsTrue();
        await Assert.That(result.Tilt).IsEqualTo(z);
        await Assert.That(result.OriginOffset).IsEqualTo(offset);
    }

    [Test]
    public async Task Should_find_a_finite_offset_when_an_in_plane_coordinate_difference_overflows()
    {
        var plane = new Plane3d(new(double.MaxValue, 0, 2), new(0, 0, 1e308));
        var line = new Line3d(new(-double.MaxValue, 0, 5), new(1e308, 0, 0));
        var found = line.TryGetPlaneDeviation(plane, out var result);

        await Assert.That(found).IsTrue();
        await Assert.That(result.Tilt).IsEqualTo(0d);
        await Assert.That(result.OriginOffset).IsEqualTo(3d).Within(1e-12);

        var level = Math.ScaleB(1, 100);
        var oblique = new Line3d(new(0, 4 * level, -3 * level), new(1, 0, 0));
        await Assert.That(oblique.TryGetPlaneDeviation(new(default, new(0, 3, 4)), out var contained)).IsTrue();
        await Assert.That(contained).IsEqualTo(default(LinePlaneDeviation));
    }

    [Test]
    public async Task Should_refuse_degenerate_directions_and_unrepresentable_offsets()
    {
        var plane = new Plane3d(default, new(0, 0, 1));
        var line = new Line3d(default, new(1, 0, 0));
        await AssertRefused(default, plane);
        await AssertRefused(line, default);
        await AssertRefused(line, plane with { Normal = new(0, 0, 1e-13) });
        await AssertRefused(line with { Origin = new(0, double.NaN, 0) }, plane);
        await AssertRefused(line with { Origin = new(0, 0, double.MaxValue) },
            plane with { Origin = new(0, 0, -double.MaxValue) });
    }

    private static async Task AssertRefused(Line3d line, Plane3d plane)
    {
        var found = line.TryGetPlaneDeviation(plane, out var result);
        await Assert.That(found).IsFalse();
        await Assert.That(result).IsEqualTo(default(LinePlaneDeviation));
    }
}
