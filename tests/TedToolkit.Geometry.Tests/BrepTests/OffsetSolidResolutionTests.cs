// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class OffsetSolidResolutionTests
{
    private const double SourceTolerance = 1e-5;
    private const double ModelingTolerance = 1e-7;

    /// <summary>Checks both signs at the source resolution boundary with a finer construction tolerance.</summary>
    [Test]
    [Arguments(1d)]
    [Arguments(-1d)]
    public async Task Should_require_a_sharp_offset_to_reach_the_source_tolerance(double sign)
    {
        // The cylinder comes from SolidCore's offset_negative_approximation_tolerance.rs.
        var source = Cylinder();
        foreach (var magnitude in new[] { SourceTolerance * .5, Math.BitDecrement(SourceTolerance) })
        {
            var distance = sign * magnitude;
            await Assert.That(() => source.OffsetSolid(distance, ModelingTolerance))
                .Throws<ArgumentOutOfRangeException>().WithMessageMatching("*source body tolerance*");
        }

        foreach (var magnitude in new[] { SourceTolerance, Math.BitIncrement(SourceTolerance) })
        {
            var distance = sign * magnitude;
            var offset = source.OffsetSolid(distance, ModelingTolerance);
            var wall = offset.Faces.ToArray().Select(face => face.SurfaceLabel).OfType<CylinderFaceLabel>().Single();
            var radius = 3 + distance;

            await Assert.That(offset.IsManifoldSolid).IsTrue();
            await Assert.That(offset.Faces.Length).IsEqualTo(3);
            await Assert.That(offset.Tolerance).IsEqualTo(ModelingTolerance);
            await Assert.That(wall.Radius).IsEqualTo(radius).Within(1e-12);
            await Assert.That(offset.GetVolume(1e-8)).IsEqualTo(Math.PI * radius * radius * (5 + 2 * distance)).Within(1e-8);
        }
    }

    /// <summary>Preserves signed-zero identity and validates the modeling tolerance before the no-op.</summary>
    [Test]
    public async Task Should_validate_and_return_the_original_solid_for_signed_zero()
    {
        var source = Cylinder();
        foreach (var distance in new[] { 0d, Math.CopySign(0, -1) })
        {
            var retained = source.OffsetSolid(distance, ModelingTolerance);

            await Assert.That(ReferenceEquals(retained, source)).IsTrue();
            await Assert.That(retained.Tolerance).IsEqualTo(SourceTolerance);
            await Assert.That(() => source.OffsetSolid(distance, tolerance: 0)).Throws<ArgumentOutOfRangeException>();
        }
    }

    /// <summary>Keeps the rounded box construction on its requested modeling tolerance.</summary>
    [Test]
    public async Task Should_keep_the_rounded_box_path_at_a_finer_modeling_tolerance()
    {
        const double distance = .25;
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10).WithTolerance(.5);

        var offset = ExactRoundBuilder.OffsetSolidWithRoundedEdges(source, distance, Brep.DefaultTolerance);

        await Assert.That(offset.IsManifoldSolid).IsTrue();
        await Assert.That(offset.Tolerance).IsEqualTo(Brep.DefaultTolerance);
        await Assert.That(offset.Faces.Length).IsGreaterThan(source.Faces.Length);
    }

    private static Brep Cylinder() => BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(1, -2, .5)), 3, 5)
        .WithTolerance(SourceTolerance);
}
