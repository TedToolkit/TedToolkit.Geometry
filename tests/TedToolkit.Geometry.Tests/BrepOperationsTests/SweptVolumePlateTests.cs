// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts a_tilted_box_pushed_aslant_through_a_plate and a_bar_plunged_aslant_into_a_plate
// in solidcore-ops/tests/swept_volume.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class SweptVolumePlateTests
{
    [Test]
    public async Task Should_cut_the_plate_with_a_tilted_box_slid_aslant(CancellationToken cancellationToken)
    {
        var plate = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-15, -15, 0)), 30, 30, 4);
        var box = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-2, -1.5, -1)), 4, 3, 2);
        // affine.rs uses rows for the three basis images and the translation. This mapping
        // reverses orientation, so the third row must be supplied explicitly.
        var pose = new Transform3d(new(-2, -1, -8), new(2d / 3, 1d / 3, 2d / 3),
            new(-2d / 3, 2d / 3, 1d / 3), new(1d / 3, 2d / 3, -2d / 3));
        await Assert.That(pose.XAxis.Cross(pose.YAxis).Dot(pose.ZAxis)).IsEqualTo(-1d);
        await CheckCut(plate, box.Transform(pose), new(4, 2, 18),
            3546.3703703703704, 2309.917225658577, cancellationToken);
    }

    [Test]
    public async Task Should_plunge_the_diamond_bar_partway_into_the_plate(CancellationToken cancellationToken)
    {
        var plate = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(0, -5, 0)), 20, 10, 4);
        // The profile lies in the YZ plane at X = 6 and extrudes to X = 14.
        var created = Frame3d.TryCreate(new(6, 0, -6), new(0, 1, 0), new(0, 0, 1), out var frame);
        await Assert.That(created).IsTrue();
        Point2d[] points = [new(0, -1), new(1, 0), new(0, 1), new(-1, 0)];
        var loop = new PlanarProfileLoop([.. points.Select((p, i) => new ProfileLine(p, points[(i + 1) % 4]))]);
        var bar = BrepPrimitives.CreateProfilePrism(new(loop), frame, 0, 8);
        await CheckCut(plate, bar, new(.3 * 8, 0, Math.Sqrt(1 - .09) * 8),
            764.8696076308298, 681.245048696171, cancellationToken);
    }

    private static async Task CheckCut(Brep stock, Brep tool, Vector3d displacement, double volume, double area,
        CancellationToken cancellationToken)
    {
        var source = BrepConverter.ToRecordWithRadialUses(tool);
        var plate = BrepConverter.ToRecordWithRadialUses(stock);
        await CheckSolid(source, cancellationToken);
        var before = JsonSerializer.Serialize(source);
        var swept = BrepOperations.SweptVolume(source, displacement, cancellationToken);
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);

        // Exercise portable reuse between the two operations and after the cut.
        var cutter = RoundTrip(swept);
        await CheckSolid(cutter, cancellationToken);
        var originalPlate = JsonSerializer.Serialize(plate);
        var originalCutter = JsonSerializer.Serialize(cutter);
        var result = BrepOperations.Boolean(plate, cutter, BrepBooleanOperation.Difference, cancellationToken: cancellationToken);
        await Assert.That(JsonSerializer.Serialize(plate)).IsEqualTo(originalPlate);
        await Assert.That(JsonSerializer.Serialize(cutter)).IsEqualTo(originalCutter);
        var cut = RoundTrip(result);
        await CheckSolid(cut, cancellationToken);

        // The pinned bench compares the finished cut's volume and area with relative tolerance 1e-6.
        var measured = BrepOperations.Measure(cut, 1e-10);
        await Assert.That((measured.SolidCount, measured.VoidCount)).IsEqualTo((1, 0));
        await Assert.That(measured.Volume).IsEqualTo(volume).Within(volume * 1e-6);
        await Assert.That(measured.SurfaceArea).IsEqualTo(area).Within(area * 1e-6);
    }

    private static BrepRecord RoundTrip(BrepRecord body) =>
        JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(body))!;

    private static async Task CheckSolid(BrepRecord record, CancellationToken cancellationToken)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var check = BrepOperations.Check(record, BrepValidationLevel.Full, cancellationToken: cancellationToken);
        await Assert.That(check.IsValid).IsTrue();
        var solid = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(solid.IsManifoldSolid).IsTrue();
        await Assert.That(solid.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward).IsTrue();
    }
}
