// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class CreateConeTests
{
    /// <summary>Reports the first modeled side or axis that does not exceed the scaled profile threshold.</summary>
    [Test]
    [Arguments(1d, 1.5e-12, 3e-12)]
    [Arguments(2d, 1.5e-12, 4e-12)]
    [Arguments(1d, 3e-12, 3e-12)]
    public async Task Should_report_the_first_short_segment_of_a_partial_cone(double topRadius, double height, double minimum)
    {
        // The equal-radius short side is pinned in partial_cone_checks_height_and_turn_before_edit_mode.
        // With top radius 2 the side is about 1 unit long, so the reported short segment is the axis.
        var error = await Assert.That(() => BrepOperations.CreateCone(Frame3d.Identity, 1, topRadius, height, 0, 90))
            .Throws<ConeSideTooShortException>();
        await Assert.That(error?.ParamName).IsEqualTo("height");
        await Assert.That(error?.Length).IsEqualTo(height);
        await Assert.That(error?.MinimumLength).IsEqualTo(minimum);
    }

    /// <summary>Preserves full-solid routing for the same height at full and near-full turns.</summary>
    [Test]
    [Arguments(360d)]
    [Arguments(359.999999d)]
    public async Task Should_keep_the_full_turn_route_for_a_short_cone(double turn)
    {
        var shape = BrepOperations.CreateCone(Frame3d.Identity, 1, 1, 1.5e-12, 0, turn);
        await Assert.That(shape.Faces.Length).IsEqualTo(3);
    }

    /// <summary>Verifies that a refused partial cone reports both modeled radii and the scaled minimum.</summary>
    [Test]
    [Arguments(0d, 0d, 0d, 2e-12)]
    [Arguments(1.5d, 0d, 0d, 4e-12)]
    [Arguments(0d, 1.5e-12, 1.5e-12, 2.0000000000015e-12)]
    [Arguments(1024d, 1e-14, 0d, 2.049e-9)]
    public async Task Should_report_both_modeled_radii_when_the_partial_cone_radii_are_within_tolerance(
        double originX, double radius, double modeledRadius, double minimum)
    {
        // The identity zero-radius case ports a_partial_cone_of_no_radius_is_refused_with_its_radii
        // from SolidCore primitive/primitive_creation/p2.rs. Other rows use its production profile formula.
        var frame = Frame3d.Identity.Translate(new(originX, 0, 0));
        var exception = await Assert.That(() => BrepOperations.CreateCone(frame, radius, radius, 1, 0, 90))
            .Throws<ConeHasNoRadiusException>();
        await Assert.That(exception?.ParamName).IsEqualTo("topRadius");
        await Assert.That(exception?.BaseRadius).IsEqualTo(modeledRadius);
        await Assert.That(exception?.TopRadius).IsEqualTo(modeledRadius);
        await Assert.That(exception?.MinimumRadius).IsEqualTo(minimum);
    }

    /// <summary>Verifies the existing argument refusals outside the measured partial profile case.</summary>
    [Test]
    [Arguments(0d, -1d, 0d, 1d, 0d, 90d, "baseRadius")]
    [Arguments(0d, 0d, -1d, 1d, 0d, 90d, "topRadius")]
    [Arguments(0d, 0d, 0d, 0d, 0d, 90d, "height")]
    [Arguments(3d, 0d, 0d, 1.5e-12, 0d, 90d, "topRadius")]
    [Arguments(0d, 0d, 0d, 1d, 0d, 359.999999d, "topRadius")]
    [Arguments(0d, 0d, 0d, 1d, 0d, 360d, "topRadius")]
    [Arguments(0d, 0d, 0d, 0d, 90d, 0d, "endAngleDegrees")]
    public async Task Should_keep_the_existing_argument_refusal(double originX, double baseRadius, double topRadius,
        double height, double start, double end, string parameter)
    {
        var frame = Frame3d.Identity.Translate(new(originX, 0, 0));
        var exception = await Assert.That(() => BrepPrimitives.CreateCone(frame, baseRadius, topRadius, height, start, end))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(exception?.GetType()).IsEqualTo(typeof(ArgumentOutOfRangeException));
        await Assert.That(exception?.ParamName).IsEqualTo(parameter);
    }

    /// <summary>Verifies that angular validation precedes frame validation, and frame validation precedes dimensions.</summary>
    [Test]
    public async Task Should_check_the_angular_interval_then_the_frame_before_cone_dimensions()
    {
        var frame = Frame3d.Identity.Translate(new(double.NaN, 0, 0));
        var angle = await Assert.That(() => BrepPrimitives.CreateCone(frame, 0, 0, 0, double.NaN, 90))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(angle?.ParamName).IsEqualTo("startAngleDegrees");

        var placement = await Assert.That(() => BrepPrimitives.CreateCone(frame, 0, 0, 0, 0, 90))
            .Throws<ArgumentException>();
        await Assert.That(placement?.GetType()).IsEqualTo(typeof(ArgumentException));
        await Assert.That(placement?.ParamName).IsEqualTo("frame");
    }

    /// <summary>Verifies that either end of a valid partial cone can have a zero radius.</summary>
    [Test]
    [Arguments(0d, 3d)]
    [Arguments(3d, 0d)]
    public async Task Should_build_a_solid_sector_when_only_one_radius_is_zero(double baseRadius, double topRadius)
    {
        var sector = BrepPrimitives.CreateCone(Frame3d.Identity, baseRadius, topRadius, 2, 0, 90);
        await Assert.That(sector.IsManifoldSolid).IsTrue();
        await Assert.That(sector.GetVolume()).IsEqualTo(1.5 * Math.PI).Within(1e-7);
    }
}
