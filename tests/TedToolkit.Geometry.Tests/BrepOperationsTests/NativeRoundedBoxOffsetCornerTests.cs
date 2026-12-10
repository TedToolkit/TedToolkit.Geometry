// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays api_offset_box_round_merge_out from SolidCore's offset.offset_executive_p2 goldens.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeRoundedBoxOffsetCornerTests
{
    /// <summary>Builds each spherical corner on its original vertex and joins it to the three incident cylindrical rounds.</summary>
    [Test]
    public async Task Should_grow_the_native_cube_with_eight_attached_spherical_corner_caps()
    {
        const double modelTolerance = 1e-6;
        const double positionSlack = 1e-9;
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var remainingCenters = source.Vertices.ToArray().Select(vertex => vertex.Point).ToHashSet();
        var stock = BrepConverter.ToRecordWithRadialUses(source);

        var record = BrepOperations.OffsetSolidWithRoundedEdges(stock, 1, modelTolerance);

        record.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(record, validateTopology: true);
        var full = result.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((26, 48, 24));
        await Assert.That((result.Shells.Length, result.Regions.Length)).IsEqualTo((2, 2));
        var bounds = result.GetBounds(BrepBoundsMode.Tight, modelTolerance);
        await Assert.That(bounds.Min.OffsetFrom(new(-1, -1, -1)).Length).IsLessThanOrEqualTo(positionSlack);
        await Assert.That(bounds.Max.OffsetFrom(new(11, 11, 11)).Length).IsLessThanOrEqualTo(positionSlack);

        var capCount = 0;
        for (var index = 0; index < result.Faces.Length; index++)
        {
            var id = new BrepFaceId(index);
            var face = result.GetFace(id);
            if (face.SurfaceLabel is not BallPatchLabel sphere)
                continue;

            capCount++;
            await Assert.That(face.TryGetBallPatch(out _)).IsTrue();
            await Assert.That(sphere.Radius).IsEqualTo(1d);
            await Assert.That(remainingCenters.Remove(sphere.Center)).IsTrue();
            var boundary = result.GetFaceEdgeIds(id);
            await Assert.That(boundary.Length).IsEqualTo(3);
            var adjacent = new HashSet<BrepFaceId>();
            foreach (var edge in boundary)
            {
                var uses = result.GetRadialEdgeUses(edge).ToArray();
                await Assert.That(uses.Length).IsEqualTo(2);
                await Assert.That(uses.Count(use => use.Face == id)).IsEqualTo(1);
                var neighbor = uses.Single(use => use.Face != id).Face;
                await Assert.That(adjacent.Add(neighbor)).IsTrue();
                var label = result.GetFace(neighbor).SurfaceLabel;
                await Assert.That(label is CylinderFaceLabel { Radius: 1 }).IsTrue();
                if (label is CylinderFaceLabel support)
                    await Assert.That(sphere.Center.OffsetFrom(support.Frame.Origin).Cross(support.Frame.ZAxis).Length)
                        .IsLessThanOrEqualTo(positionSlack);
            }
        }
        await Assert.That(capCount).IsEqualTo(8);
        await Assert.That(remainingCenters.Count).IsEqualTo(0);
    }
}
