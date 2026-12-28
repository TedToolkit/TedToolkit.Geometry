// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-ops/tests/measure.rs::a_thin_ring_measures_the_same_turned_off_its_axis
// and solidcore-kernel/src/mass/integrator/properties.rs's box and tube differences.

namespace TedToolkit.Geometry.Tests;

internal sealed class TurnedMassOperationTests
{
    private const double Accuracy = 1e-8;

    [Test]
    [Arguments(.001)]
    [Arguments(.00002)]
    public async Task Should_measure_the_cone_remainder_in_three_orientations(double width)
    {
        var r = 30000d - width;
        var exact = Math.PI * (4 * r * width * width / 3 + 4 * width * width * width / 9);
        var reference = 0d;
        for (var turn = 0; turn < 3; turn++)
        {
            var cone = BrepPrimitives.CreateCone(Frame3d.Identity, 30000, 0, 40000);
            var drill = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(0, 0, -10000)), r, 60000);
            var ring = Brep.Boolean(cone, drill, BrepBooleanOperation.Difference).Transform(Rotation(turn));
            var mass = await CheckVolume(ring, exact);

            // Use row three of the authored matrix, as in measure.rs. The
            // centroid on the unturned remainder sets the comparison scale.
            var height = mass.Centroid.GetSignedProjection(default, Rotation(turn).ZAxis);
            if (turn == 0)
                reference = height;
            await Assert.That(Math.Abs(height - reference)).IsLessThanOrEqualTo(.001 * reference);
        }
    }

    [Test]
    [Arguments(0)]
    [Arguments(1)]
    public async Task Should_measure_the_closed_shell_from_a_nested_box_difference(int turn)
    {
        var frame = Frame3d.Identity.Translate(new(-30, -35, 10));
        var outer = BrepPrimitives.CreateBox(frame, 200, 400, 300);
        var inner = BrepPrimitives.CreateBox(frame.Translate(new(.5, .5, .5)), 199, 399, 299);
        var shell = Brep.Boolean(outer, inner, BrepBooleanOperation.Difference);
        if (turn != 0)
            shell = shell.Transform(Rotation(turn));
        await CheckVolume(shell, 200d * 400 * 300 - 199d * 399 * 299);
    }

    [Test]
    public async Task Should_keep_the_small_difference_between_the_two_tilted_cylinder_volumes()
    {
        var frame = Frame3d.Identity.Translate(new(5, -3, 2));
        var outer = BrepPrimitives.CreateCylinder(frame, 1000, 10);
        var bore = BrepPrimitives.CreateCylinder(frame.Translate(new(0, 0, -1)), 999.99, 12);
        var tube = Brep.Boolean(outer, bore, BrepBooleanOperation.Difference).Transform(Rotation(1));
        await CheckVolume(tube, Math.PI * (1000d * 1000 - 999.99 * 999.99) * 10);
    }

    private static async Task<BrepMassProperties> CheckVolume(Brep body, double exact)
    {
        var measured = body.TryGetMassProperties(1, default, out var mass, Accuracy);
        await Assert.That(measured).IsTrue();
        // The smaller ring's volume is below 1. Scaling by one here would allow a percent error.
        await Assert.That(Math.Abs(mass.Volume - exact)).IsLessThanOrEqualTo(1e-6 * exact);
        return mass;
    }

    private static Transform3d Rotation(int turn) => turn switch
    {
        0 => Transform3d.Identity,
        1 => new(default, new(1, 0, 0), new(0, .6, -.8), new(0, .8, .6)),
        2 => new(default, new(.6, -.224, .768), new(.8, .168, -.576), new(0, .96, .28)),
        _ => throw new ArgumentOutOfRangeException(nameof(turn)),
    };
}
