// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the ordinary unbored cylinder from solidcore-ops/src/offset/tests.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class OrdinaryCylinderRimDraftParityTests
{
    [Test]
    [Arguments(14.78, 44_113.655_202)]
    [Arguments(14.7826, 44_114.283_430)]
    [Arguments(14.7829, 44_114.355_904)]
    [Arguments(14.79, 44_116.070_287)]
    [Arguments(15d, 44_166.059_856)]
    [Arguments(18d, 44_755.735_525)]
    [Arguments(20d, 45_053.297_035)]
    public async Task Should_draft_the_ordinary_cylinder_and_keep_native_rim_origins(double degrees, double expectedVolume)
    {
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 20.5, 36);
        var cutter = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-30, 11, -5)), 60, 20, 50);
        var source = Brep.Boolean(cylinder, cutter, BrepBooleanOperation.Difference);
        var input = BrepConverter.ToRecordWithRadialUses(source);
        var flat = Enumerable.Range(0, source.Faces.Length).Select(index => new BrepFaceId(index)).Single(id =>
        {
            var bounds = source.GetFaceBounds(id, BrepBoundsMode.Tight);
            return Math.Abs(bounds.Min.Y - 11) < 1e-8 && Math.Abs(bounds.Max.Y - 11) < 1e-8;
        });
        var expectedAngle = degrees * Math.PI / 180;
        var draft = new SurfaceDraft(new Plane3d(new(0, 0, 36), new(0, 0, 1)), new(0, 0, 1), expectedAngle);

        var edit = BrepOperations.DraftFacesWithHistory(input, [flat], SurfaceConverter.ToRecord(draft));
        var portable = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(edit.Body))!;
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(portable, validateTopology: true);

        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(result.CheckTopology()).IsEmpty();
        if (degrees == 14.78)
            await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.GetVolume(1e-7)).IsEqualTo(expectedVolume).Within(.001);
        edit.History.ValidateCounts(new(result.Faces.Length, result.Edges.Length), [new(input.Faces.Length, input.Edges.Length)]);

        var flatOrigin = BrepHistoryFaceOrigin.Face(0, flat.Index);
        var drafted = Enumerable.Range(0, edit.History.Faces.Length).Single(index => edit.History.Faces[index] is
            { Change: BrepHistoryChange.Modified, Origins: [var origin] } && origin == flatOrigin);
        await Assert.That(result.GetFace(new(drafted)).DraftedSurface?.Draft.AngleRadians).IsEqualTo(expectedAngle);

        if (degrees > 14.7826)
        {
            var walls = Enumerable.Range(0, source.Faces.Length)
                .Where(index => source.GetFace(new(index)).SurfaceLabel is CylinderFaceLabel)
                .Select(index => BrepHistoryFaceOrigin.Face(0, index)).ToHashSet();
            var merged = edit.History.Faces.Single(face => face.Change == BrepHistoryChange.Merged);
            await Assert.That(walls.Count).IsEqualTo(2);
            await Assert.That(merged.Origins.Length).IsEqualTo(2);
            await Assert.That(walls.SetEquals(merged.Origins)).IsTrue();
        }

        // The native downstream fillet checks both directions of the edge mapping on reopening.
        if (degrees is 14.78 or 14.79 or 20)
        {
            foreach (var point in new Point3d[] { new(0, 11, 36), new(12.3, -16.4, 36) })
            {
                var before = PickInteriorEdge(source, point);
                var after = PickInteriorEdge(result, point);
                var origin = new BrepHistoryEdgeOrigin.Edge(0, before.Index);
                var actual = edit.History.Edges[after.Index].Origins;
                await Assert.That(actual.Length).IsEqualTo(1).Because(point.ToString());
                await Assert.That(actual[0]).IsEqualTo(origin).Because(point.ToString());
                await Assert.That(edit.History.Edges.Count(edge => edge.Origins.Contains(origin))).IsEqualTo(1)
                    .Because(point.ToString());
            }
        }
    }

    private static BrepEdgeId PickInteriorEdge(Brep body, Point3d point) =>
        Enumerable.Range(0, body.Edges.Length).Select(index => new BrepEdgeId(index)).Single(id =>
            body.ClosestPointOnEdge(id, point, 1e-8) is { Distance: < 1e-8, EdgeParameter: { } parameter } &&
            body.GetEdge(id).Interval is var interval && interval.Min < parameter && parameter < interval.Max);
}
