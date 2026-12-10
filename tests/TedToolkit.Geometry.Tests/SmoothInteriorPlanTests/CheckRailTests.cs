// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests.SmoothInteriorPlanTests;

internal sealed class CheckRailTests
{
    /// <summary>Checks both regular normals and accepts tangential jumps at a compatible rail.</summary>
    [Test]
    public async Task Should_accept_certified_tangential_jump_intervals()
    {
        var left = RegularJet();
        var right = left with
        {
            StationFirst = left.StationFirst with { HeightDerivative = new(1, 0, 0) },
            StationSecond = left.StationSecond with { Value = new(0, 1, 0) },
        };
        await Assert.That(SmoothInteriorPlan.CheckRail(left, right)).IsTrue();
    }

    /// <summary>Requires upper bounds inside tolerance even when every difference interval includes zero.</summary>
    [Test]
    public async Task Should_reject_wide_intervals_that_contain_zero()
    {
        var left = RegularJet();
        RoundedVector3d wide = new(0, 0, new(-1e-7, 1e-7));
        var position = left with { Section = left.Section with { Value = wide } };
        var stationFirst = left with { StationFirst = left.StationFirst with { Value = new(1, 0, wide.Z) } };
        var mixed = left with { StationFirst = left.StationFirst with { HeightDerivative = wide } };
        var stationSecond = left with { StationSecond = left.StationSecond with { Value = wide } };
        foreach (var right in new[] { position, stationFirst, mixed, stationSecond })
            await Assert.That(SmoothInteriorPlan.CheckRail(left, right)).IsFalse();
    }

    /// <summary>Uses the normal length when comparing a projected jump to the rail tolerance.</summary>
    [Test]
    public async Task Should_accept_a_small_normalized_jump_with_a_long_normal()
    {
        var jet = RegularJet();
        var left = jet with { StationFirst = jet.StationFirst with { Value = new(100, 0, 0) } };
        var right = left with { StationFirst = left.StationFirst with { HeightDerivative = new(0, 0, 8e-12) } };
        await Assert.That(SmoothInteriorPlan.CheckRail(left, right)).IsTrue();
    }

    /// <summary>Uses the lower component magnitude when uncertain data sets the numerical scale.</summary>
    [Test]
    public async Task Should_reject_a_jump_even_when_the_possible_scale_is_large()
    {
        var jet = RegularJet();
        var left = jet with { StationSecond = jet.StationSecond with { HeightSecondDerivative = new(new(1, 1e8), 0, 0) } };
        var right = left with { StationFirst = left.StationFirst with { HeightDerivative = new(0, 0, 1e-9) } };
        await Assert.That(SmoothInteriorPlan.CheckRail(left, right)).IsFalse();
    }

    /// <summary>Requires a strictly positive lower bound for each rail frame's normal length.</summary>
    [Test]
    public async Task Should_reject_a_singular_possible_normal()
    {
        var regular = RegularJet();
        var singular = regular with { Section = regular.Section with { HeightDerivative = new(1, 0, 0) } };
        await Assert.That(SmoothInteriorPlan.CheckRail(singular, singular)).IsFalse();
    }

    private static SmoothInteriorSectionJet RegularJet() =>
        new(new(default, new(0, 1, 0), default), new(new(1, 0, 0), default, default), default);
}
