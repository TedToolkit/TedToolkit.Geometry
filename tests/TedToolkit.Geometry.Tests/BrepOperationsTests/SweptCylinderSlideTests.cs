// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts a_drum_pushed_through_a_plate and an_end_mill_slid_across_a_block
// in solidcore-ops/tests/swept_volume.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class SweptCylinderSlideTests
{
    [Test]
    public async Task Should_push_the_drum_through_the_plate(CancellationToken cancellationToken)
    {
        // along_x rotates the cylinder by π/2 about Y, then translates its base.
        var created = Frame3d.TryCreate(new(6, 0, -5), new(0, 0, -1), new(0, 1, 0), out var frame);
        await Assert.That(created).IsTrue();
        var cutter = await Slide(frame, 2, 8, new(0, 0, 16), new(10, 0, 3), cancellationToken);
        await CheckCut(cutter, 4, 672, 672, cancellationToken);
    }

    [Test]
    public async Task Should_slide_the_end_mill_across_the_block(CancellationToken cancellationToken)
    {
        var frame = Frame3d.Identity.Translate(new(-5, 0, 7));
        var cutter = await Slide(frame, 2, 8, new(30, 0, 0), new(10, 0, 11), cancellationToken);
        await CheckCut(cutter, 10, 1760, 1096, cancellationToken);
    }

    [Test]
    public async Task Should_preserve_the_direction_of_a_negative_diagonal_slide(CancellationToken cancellationToken)
    {
        var frame = Frame3d.Identity.Translate(new(7, 1, -2));
        await Slide(frame, 1.5, 5, new(-6, -8, 0), new(4, -3, .5), cancellationToken);
    }

    [Test]
    public async Task Should_refuse_an_oblique_slide_and_propagate_cancellation(CancellationToken cancellationToken)
    {
        var cylinder = Record(BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 5));
        var before = JsonSerializer.Serialize(cylinder);
        await Assert.That(() => BrepOperations.SweptVolume(cylinder, new(2, 1, 3), cancellationToken))
            .Throws<NotSupportedException>();
        var canceled = new CancellationToken(canceled: true);
        var error = await Assert.That(() => BrepOperations.SweptVolume(cylinder, new(2, 1, 0), canceled))
            .Throws<OperationCanceledException>();
        await Assert.That(error!.CancellationToken).IsEqualTo(canceled);
        await Assert.That(JsonSerializer.Serialize(cylinder)).IsEqualTo(before);
    }

    private static async Task<BrepRecord> Slide(Frame3d frame, double radius, double height, Vector3d displacement,
        Point3d centroid, CancellationToken cancellationToken)
    {
        var source = Record(BrepPrimitives.CreateCylinder(frame, radius, height));
        await CheckSolid(source, cancellationToken);
        var before = JsonSerializer.Serialize(source);
        var swept = RoundTrip(BrepOperations.SweptVolume(source, displacement, cancellationToken));
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);
        var body = await CheckSolid(swept, cancellationToken);

        // The swept section is two semicircles joined by the two straight paths of tangency.
        var section = Math.PI * radius * radius + 2 * radius * displacement.Length;
        var perimeter = Math.Tau * radius + 2 * displacement.Length;
        await CheckMeasures(swept, section * height, 2 * section + perimeter * height, 1e-8);
        await Assert.That(body.TryGetMassProperties(1, default, out var properties, 1e-10)).IsTrue();
        await Assert.That(properties.Centroid.TryGetDistance(centroid, out var gap)).IsTrue();
        await Assert.That(gap.Value + gap.ErrorBound).IsLessThan(1e-8);
        return swept;
    }

    private static async Task CheckCut(BrepRecord cutter, double height, double volume, double area,
        CancellationToken cancellationToken)
    {
        var block = Record(BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(0, -5, 0)), 20, 10, height));
        var originalBlock = JsonSerializer.Serialize(block);
        var originalCutter = JsonSerializer.Serialize(cutter);
        var result = BrepOperations.Boolean(block, cutter, BrepBooleanOperation.Difference, cancellationToken: cancellationToken);
        await Assert.That(JsonSerializer.Serialize(block)).IsEqualTo(originalBlock);
        await Assert.That(JsonSerializer.Serialize(cutter)).IsEqualTo(originalCutter);
        var cut = RoundTrip(result);
        await CheckSolid(cut, cancellationToken);
        await CheckMeasures(cut, volume, area, 1e-6);
    }

    private static async Task CheckMeasures(BrepRecord record, double volume, double area, double relative)
    {
        var measured = BrepOperations.Measure(record, 1e-10);
        await Assert.That((measured.SolidCount, measured.VoidCount)).IsEqualTo((1, 0));
        await Assert.That(measured.Volume).IsEqualTo(volume).Within(relative * volume);
        await Assert.That(measured.SurfaceArea).IsEqualTo(area).Within(relative * area);
    }

    private static async Task<Brep> CheckSolid(BrepRecord record, CancellationToken cancellationToken)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var check = BrepOperations.Check(record, BrepValidationLevel.Full, cancellationToken: cancellationToken);
        await Assert.That(check.IsValid).IsTrue();
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward).IsTrue();
        return body;
    }

    private static BrepRecord Record(Brep body) => RoundTrip(BrepConverter.ToRecordWithRadialUses(body));

    private static BrepRecord RoundTrip(BrepRecord record) => JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
}
