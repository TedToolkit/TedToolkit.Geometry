// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests;

internal sealed class ScrewMotionQueriesTests
{
    private static readonly Line3d Vertical = new(default, new(0, 0, 1));

    [Test]
    [Arguments(20d, -22d, -18d)]
    [Arguments(-20d, 18d, 22d)]
    [Arguments(0d, -2d, 2d)]
    public async Task Should_match_the_pinned_offset_axial_sections(double center, double minimum, double maximum)
    {
        // SolidCraft crates/kernel/src/helix.rs::a_screw_section_is_refused_only_where_it_folds.
        // The circle extrema occur at axial-plane coordinates x = center ± radius.
        Point3d[] points = [new(center - 2, 5, 0), new(center, 5, 2),
            new(center + 2, 5, 0), new(center, 5, -2)];
        await AssertRange(Vertical, new(0, -1, 0), 8, points, minimum, maximum);
    }

    [Test]
    public async Task Should_match_the_pinned_transverse_and_tilted_sections()
    {
        var rise = 8 / Math.Tau;
        await AssertRange(Vertical, new(0, 0, 1), 8, [new(18, 0, 0), new(22, 0, 0)], rise, rise);

        var sine = 1 / Math.Sqrt(2);
        Point3d[] tilted = [new(-2, 0, 0), new(0, 2 * sine, 2 * sine),
            new(2, 0, 0), new(0, -2 * sine, -2 * sine)];
        await AssertRange(Vertical, new(0, -1, 1), 8, tilted, (rise - 2) * sine, (rise + 2) * sine);
        await AssertRange(Vertical with { Direction = new(0, 0, -1) }, new(0, -1, 1), 8,
            tilted, -(rise + 2) * sine, -(rise - 2) * sine);
        await AssertRange(Vertical, new(0, -1, 1), -8, tilted, (-rise - 2) * sine, (-rise + 2) * sine);
    }

    [Test]
    public async Task Should_keep_the_finite_normal_speed_across_large_axial_offsets()
    {
        var axis = new Line3d(new(double.MaxValue, 10, 4), new(1e308, 0, 0));
        Point3d[] points = [new(-double.MaxValue, 10, -3), new(-double.MaxValue, 10, 8)];
        await AssertRange(axis, new(0, 4, 0), 8, points, -4, 7);

        var level = Math.ScaleB(1, 100);
        await AssertRange(new(default, new(0, 3, 4)), new(1, 0, 0), 8,
            [new(0, 3 * level, 4 * level)], 0, 0);
    }

    [Test]
    public async Task Should_refuse_invalid_inputs_and_unrepresentable_speeds()
    {
        var normal = new Vector3d(1, 0, 0);
        Point3d[] valid = [new(1, 2, 3)];
        await AssertRefused(Vertical, normal, 8, []);
        await AssertRefused(default, normal, 8, valid);
        await AssertRefused(Vertical, new(1e-13, 0, 0), 8, valid);
        await AssertRefused(Vertical, normal, double.NaN, valid);
        await AssertRefused(Vertical, normal, 8, [.. valid, new(0, double.PositiveInfinity, 0)]);
        await AssertRefused(Vertical with { Origin = new(0, double.MaxValue, 0) },
            normal, 8, [new(0, -double.MaxValue, 0)]);
    }

    private static async Task AssertRange(Line3d axis, Vector3d normal, double pitch, Point3d[] points,
        double minimum, double maximum)
    {
        var found = ScrewMotionQueries.TryGetNormalSpeedRange(axis, normal, pitch, points, out var range);
        await Assert.That(found).IsTrue();
        await Assert.That(range.Minimum).IsEqualTo(minimum).Within(1e-12);
        await Assert.That(range.Maximum).IsEqualTo(maximum).Within(1e-12);
    }

    private static async Task AssertRefused(Line3d axis, Vector3d normal, double pitch, Point3d[] points)
    {
        var found = ScrewMotionQueries.TryGetNormalSpeedRange(axis, normal, pitch, points, out var range);
        await Assert.That(found).IsFalse();
        await Assert.That(range).IsEqualTo((0d, 0d));
    }
}
