// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class OffsetSolidCollapseTests
{
    private const string Fixture = "inward_offsets";
    private const string Reference = "TEDTOOLKIT_INWARD_OFFSETS_REFERENCE";
    private static readonly Frame3d ShiftedFrame = Frame3d.Identity.Translate(new(3, -4, 5));

    [Test]
    [Arguments("sphere-before", -9.9)]
    [Arguments("sphere-at", -10d)]
    [Arguments("sphere-past", -10.1)]
    [Arguments("sphere-within-tolerance", -9.999999)]
    [Arguments("sphere-center-unextended", -10d)]
    [Arguments("box-before", -4.9)]
    [Arguments("box-at", -5d)]
    [Arguments("box-past", -6d)]
    [Arguments("thin-box-before", -2.9)]
    [Arguments("thin-box-positive-sliver", -2.999999)]
    [Arguments("thin-box-at", -3d)]
    [Arguments("thin-box-past", -3.1)]
    [Arguments("thin-box-second-at", -4d)]
    [Arguments("thin-box-second-past", -5d)]
    [Arguments("thin-box-all-at", -6d)]
    [Arguments("thin-box-all-past", -7d)]
    [Arguments("two-short-box-at", -3d)]
    [Arguments("two-short-box-past", -3.1)]
    [Arguments("two-long-box-at", -3d)]
    [Arguments("two-long-box-past", -3.1)]
    [Arguments("short-cylinder-before", -2.9)]
    [Arguments("short-cylinder-at", -3d)]
    [Arguments("short-cylinder-past", -3.1)]
    [Arguments("tall-cylinder-before", -3.9)]
    [Arguments("tall-cylinder-at", -4d)]
    [Arguments("tall-cylinder-past", -4.1)]
    public async Task Should_match_the_pinned_solid_empty_and_refused_insets(string key, double distance)
    {
        var expected = (await SolidCoreReference.ReadObservations(Fixture, Reference))[key];
        var source = ReadSource(key);
        if (expected[0] == -1)
        {
            await Assert.That(() => source.OffsetSolid(distance)).Throws<InvalidOperationException>();
            await Assert.That(source.IsManifoldSolid).IsTrue();
            return;
        }

        var offset = source.OffsetSolid(distance);
        await Assert.That(offset.CheckTopology()).IsEmpty();
        await Assert.That(offset.Faces.Length).IsEqualTo((int)expected[1]);
        await Assert.That(offset.Edges.Length).IsEqualTo((int)expected[2]);
        await Assert.That(offset.Vertices.Length).IsEqualTo((int)expected[3]);
        await Assert.That(offset.Regions.Length).IsEqualTo((int)expected[4]);
        await Assert.That(offset.IsManifoldSolid).IsEqualTo(expected[5] == 1);
        await Assert.That(offset.Tolerance).IsEqualTo(expected[6]).Within(1e-14);
        await Assert.That(offset.CheckSoundness().IsSoundResult(inputWasManifoldSolid: true)).IsEqualTo(expected[7] == 1);
        await Assert.That(source.IsManifoldSolid).IsTrue();
        if (expected[0] == 0)
            await Assert.That(offset.Regions.ToArray().Single().IsExterior).IsTrue();
    }

    [Test]
    public async Task Should_report_the_pinned_empty_status_at_the_portable_entry_point()
    {
        var native = (await SolidCoreReference.ReadObservations(Fixture, Reference))["sphere-portable-at"];
        var record = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateSphere(ShiftedFrame, 10));

        await Assert.That(native[0]).IsEqualTo(0);
        await Assert.That(() => BrepOperations.OffsetSolid(record, -10)).Throws<BrepOffsetEmptyException>();
        await Assert.That(record.Faces.Length).IsEqualTo((int)native[1]);
    }

    [Test]
    [Arguments("sphere-below-creation-tolerance", 10d / 1024, .5 / 1024)]
    [Arguments("sphere-at-creation-tolerance", 10d / 1024, 1d / 1024)]
    [Arguments("sphere-below-tolerance", 1d / 1024, .5 / 1024)]
    [Arguments("sphere-at-tolerance", 1d / 1024, 1d / 1024)]
    [Arguments("sphere-above-tolerance", 1d / 1024, 2d / 1024)]
    public async Task Should_distinguish_exhaustion_from_a_boundary_inside_the_modeling_tolerance(string key, double tolerance,
        double remainingRadius)
    {
        var native = (await SolidCoreReference.ReadObservations(Fixture, Reference))[key];
        var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity, 1).WithTolerance(tolerance);
        var distance = remainingRadius - 1;
        if (native[0] == -1 || native[7] == 0)
        {
            await Assert.That(() => sphere.OffsetSolid(distance)).Throws<InvalidOperationException>();
            return;
        }

        var offset = sphere.OffsetSolid(distance);
        await Assert.That(offset.Faces.Length).IsEqualTo((int)native[1]);
        await Assert.That(offset.IsManifoldSolid).IsEqualTo(native[5] == 1);
        await Assert.That(offset.Tolerance).IsEqualTo(tolerance);
    }

    [Test]
    public async Task Should_preserve_the_empty_kernel_result_through_record_and_boolean_queries()
    {
        const double tolerance = 2e-5;
        var source = BrepPrimitives.CreateBox(ShiftedFrame, 8, 6, 10);
        var empty = source.OffsetSolid(-3, tolerance);
        var record = BrepConverter.ToRecordWithRadialUses(empty);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);

        await Assert.That(restored.Tolerance).IsEqualTo(tolerance);
        await Assert.That(restored.Regions.ToArray().Single().IsExterior).IsTrue();
        await Assert.That(Brep.Boolean(source, restored, BrepBooleanOperation.Intersection).Faces.Length).IsEqualTo(0);
        await Assert.That(Brep.Boolean(source, restored, BrepBooleanOperation.Union)).IsEqualTo(source);
    }

    [Test]
    public async Task Should_detect_the_same_opposing_support_events_after_rigid_placement()
    {
        await Assert.That(Frame3d.TryCreate(new(13, -28, 2), new(.6, .8, 0), new(-.48, .36, .8), out var frame)).IsTrue();
        var placed = BrepPrimitives.CreateBox(frame, 12, 8, 6);

        await Assert.That(placed.OffsetSolid(-3).Faces.Length).IsEqualTo(0);
        await Assert.That(() => placed.OffsetSolid(-3.1)).Throws<InvalidOperationException>();
        await Assert.That(placed.OffsetSolid(-7).Faces.Length).IsEqualTo(0);
    }

    private static Brep ReadSource(string key)
    {
        if (key.StartsWith("sphere-", StringComparison.Ordinal))
            return BrepPrimitives.CreateSphere(key == "sphere-center-unextended" ? Frame3d.Identity : ShiftedFrame, 10);
        if (key.StartsWith("thin-box-", StringComparison.Ordinal))
            return BrepPrimitives.CreateBox(key.StartsWith("thin-box-second-", StringComparison.Ordinal) ||
                key.StartsWith("thin-box-all-", StringComparison.Ordinal) ? ShiftedFrame : Frame3d.Identity, 12, 8, 6);
        if (key.StartsWith("two-short-", StringComparison.Ordinal))
            return BrepPrimitives.CreateBox(ShiftedFrame, 10, 6, 6);
        if (key.StartsWith("two-long-", StringComparison.Ordinal))
            return BrepPrimitives.CreateBox(ShiftedFrame, 10, 10, 6);
        if (key.StartsWith("short-cylinder-", StringComparison.Ordinal))
            return BrepPrimitives.CreateCylinder(Frame3d.Identity, 4, 6);
        if (key.StartsWith("tall-cylinder-", StringComparison.Ordinal))
            return BrepPrimitives.CreateCylinder(Frame3d.Identity, 4, 12);
        return BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
    }
}
