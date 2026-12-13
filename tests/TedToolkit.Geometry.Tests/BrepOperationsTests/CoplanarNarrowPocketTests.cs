// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-ops/tests/boolean.rs::coplanar_pocket_with_narrow_gap_cuts_cleanly_across_record_roundtrip.

using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class CoplanarNarrowPocketTests
{
    [Test]
    [Arguments(false, false)]
    [Arguments(true, false)]
    [Arguments(false, true)]
    [Arguments(true, true)]
    public async Task Coplanar_subtraction_preserves_the_wall_between_close_parallel_edges(bool exchangeStock, bool exchangePocket)
    {
        const double gap = 1.3169768e-5;
        const double scale = 10;
        var stock = Box(new(-16.5, -47.5, -102.25), 33, 95, 102.25);
        var outer = Box(new(-14.625 * scale, -45.375 * scale, -100.5 * scale),
            29.25 * scale, 90.75 * scale, 100.5 * scale);
        var notch = Box(new(-20 * scale, 37.875 * scale, -101 * scale),
            (34.625 - gap) * scale, 2 * scale, 102 * scale);
        var enlarged = Brep.Boolean(outer, notch, BrepBooleanOperation.Difference);
        var pocket = enlarged.Scale(new(1 / scale, 1 / scale, 1 / scale));
        await Assert.That((pocket.Faces.Length, pocket.Edges.Length, pocket.Vertices.Length)).IsEqualTo((10, 24, 16));
        if (exchangeStock) stock = ExchangeWithCoplanarFaceFirst(stock);
        if (exchangePocket) pocket = ExchangeWithCoplanarFaceFirst(pocket);
        var cut = Brep.Boolean(stock, pocket, BrepBooleanOperation.Difference);
        var record = BrepConverter.ToRecordWithRadialUses(cut);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((15, 36, 24));
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid && result.IsManifoldSolid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(Math.Abs(result.GetVolume(1e-8) - (59662.03125 - 201 * gap))).IsLessThan(1e-4);
        foreach (var (x, isVoid) in new[] { (14.625 - .001, false), (14.625 - gap / 2, true), (14.625 + .001, false) })
        {
            var region = result.ClassifyPoint(new(x, 38.875, -50), tolerance: 1e-8, bodyTolerance: 1e-8).Region;
            await Assert.That(region.HasValue && result.GetRegion(region.Value).IsVoid == isVoid).IsTrue();
        }

        static Brep Box(Vector3d position, double width, double depth, double height) =>
            BrepPrimitives.CreateBox(Frame3d.Identity.Translate(position), width, depth, height);
    }

    private static Brep ExchangeWithCoplanarFaceFirst(Brep body)
    {
        // The pinned writer visits the coplanar cap first. Make that order explicit in the portable shell walk.
        var coplanar = Enumerable.Range(0, body.Faces.Length).Single(i =>
            body.GetFace(new(i)).Surface.ControlPoints.ToArray().All(p => Math.Abs(p.Z) <= 1e-12));
        var record = BrepConverter.ToRecordWithRadialUses(body);
        var ordered = record with
        {
            Shells = [.. record.Shells.Select(shell => shell with
            {
                Faces = [.. shell.Faces.OrderBy(use => use.Face == coplanar ? 0 : 1)],
            })],
        };
        var canonical = ordered.CreateCanonicalPart();
        if (canonical.SourceFaces[0] != coplanar) throw new InvalidOperationException("The exchanged cap must be the first face.");
        canonical.Record.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(canonical.Record, validateTopology: true);
    }
}
