// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-ops/tests/boolean.rs::make_other_faces_handles_many_disjoint_touching_and_nested_solids.

using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class DisjointNestedBooleanTests
{
    [Test]
    public async Task A_union_of_separate_and_overlapping_boxes_preserves_the_solid_inside_a_cavity()
    {
        var operation = BrepBooleanOperation.Union;
        var island = Box(99.5, 4.5, 4.5);
        var primary = Brep.FoldBoolean([.. Enumerable.Range(0, 12).Select(i => Box(3 * i, 0, 0)), island], operation);
        var hollow = Brep.Boolean(Box(95, 0, 0, 10), Box(97, 2, 2, 6), BrepBooleanOperation.Difference);
        var other = Brep.FoldBoolean([.. Enumerable.Range(0, 12).Select(i => Box(3 * i, 5, 0)),
            .. Enumerable.Range(0, 4).Select(i => Box(3 * i + .5, 0, 0)), hollow], operation);
        await Assert.That(primary.GetMaterialCensus()).IsEqualTo((13, 0));
        await Assert.That(hollow.GetMaterialCensus()).IsEqualTo((1, 1));
        await Assert.That(other.GetMaterialCensus()).IsEqualTo((17, 1));
        var joined = Brep.Boolean(primary, other, operation);
        await Assert.That(joined.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var record = BrepConverter.ToRecordWithRadialUses(joined);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid && body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((26, 1));
        // Eight untouched cubes, four joined pairs, twelve disjoint cubes, the hollow box and the enclosed cube.
        const double expected = 8 + 4 * 1.5 + 12 + (1000 - 216) + 1;
        await Assert.That(Math.Abs(body.GetVolume(1e-7) - expected)).IsLessThanOrEqualTo(1e-7 * expected);

        var owners = new List<BrepRegionId>();
        foreach (var (point, isVoid, isExterior) in new[] { (new Point3d(100, 5, 5), false, false),
            (new Point3d(98, 5, 5), true, false), (new Point3d(96, 5, 5), false, false),
            (new Point3d(106, 5, 5), true, true), (new Point3d(1.25, .5, .5), false, false),
            (new Point3d(9.25, 5.5, .5), false, false) })
        {
            var id = body.ClassifyPoint(point).Region ?? throw new InvalidOperationException("Expected an interior region witness.");
            var region = body.GetRegion(id);
            await Assert.That((region.IsVoid, region.IsExterior)).IsEqualTo((isVoid, isExterior));
            owners.Add(id);
        }
        await Assert.That(owners.Distinct().Count()).IsEqualTo(owners.Count);
    }

    private static Brep Box(double x, double y, double z, double side = 1) =>
        BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(x, y, z)), side, side, side);
}
