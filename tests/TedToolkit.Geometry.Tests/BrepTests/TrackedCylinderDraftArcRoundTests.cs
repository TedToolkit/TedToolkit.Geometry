// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the selected arc in solidcore-ops/src/offset/tests.rs::a_drafted_cylinder_flat_keeps_the_top_edge_for_a_later_fillet.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class TrackedCylinderDraftArcRoundTests
{
    private const double PickTolerance = 1e-8;
    private const double Radius = .25;

    [Test]
    // Single native edge picked on each separately reopened body at SolidCore 374713f0.
    [Arguments(14.78, 5, 9, 6, 1, 44112.48170773028, .25)]
    [Arguments(14.79, 6, 13, 9, 2, 44114.89679254763, .10355339059327175)]
    [Arguments(20d, 6, 13, 9, 2, 45052.12336345895, .10355339059327175)]
    public async Task Should_round_the_tracked_neutral_arc_on_a_reopened_body(double degrees,
        int faceCount, int edgeCount, int vertexCount, int roundFaceCount, double volume, double seamDistance)
    {
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 20.5, 36);
        var cutter = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-30, 11, -5)), 60, 20, 50);
        var source = Brep.Boolean(cylinder, cutter, BrepBooleanOperation.Difference);
        var flat = Enumerable.Range(0, source.Faces.Length).Select(index => new BrepFaceId(index)).Single(id =>
        {
            var bounds = source.GetFaceBounds(id, BrepBoundsMode.Tight);
            return Math.Abs(bounds.Min.Y - 11) < PickTolerance && Math.Abs(bounds.Max.Y - 11) < PickTolerance;
        });
        var witness = new Point3d(12.3, -16.4, 36);
        var continuation = new Point3d(20, 4.5, 36);
        var oldSeam = new Point3d(20.5, 0, 36);
        var original = PickEdge(source, witness);
        var input = BrepConverter.ToRecordWithRadialUses(source);
        var draft = new SurfaceDraft(new(new(0, 0, 36), new(0, 0, 1)), new(0, 0, 1), degrees * Math.PI / 180);
        var edit = BrepOperations.DraftFacesWithHistory(input, [flat], SurfaceConverter.ToRecord(draft));

        var json = JsonSerializer.Serialize(edit.Body);
        var reopened = JsonSerializer.Deserialize<BrepRecord>(json)
            ?? throw new InvalidDataException("The drafted cylinder must survive portable exchange.");
        reopened.ValidateTopology(requireMatchingTrimParameters: true);
        var drafted = BrepConverter.ToKernel(reopened, validateTopology: true);
        var selected = PickEdge(drafted, witness);
        await Assert.That(PickEdge(drafted, continuation) == selected).IsFalse();
        edit.History.ValidateCounts(new(drafted.Faces.Length, drafted.Edges.Length), [new(source.Faces.Length, source.Edges.Length)]);
        var origin = new BrepHistoryEdgeOrigin.Edge(0, original.Index);
        var origins = edit.History.Edges[selected.Index].Origins;
        await Assert.That(origins.Length).IsEqualTo(1);
        await Assert.That(origins[0]).IsEqualTo(origin);
        await Assert.That(edit.History.Edges.Count(edge => edge.Origins.Contains(origin))).IsEqualTo(1);

        var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(reopened, [new(selected, Radius)],
            out var rounded, out var roundFaces, out var refusal);
        await Assert.That(accepted).IsTrue().Because($"{degrees} degrees, edge {selected.Index}: {refusal}");
        await Assert.That(refusal).IsNull();
        await Assert.That(roundFaces.Length).IsEqualTo(roundFaceCount);
        await Assert.That(JsonSerializer.Serialize(reopened)).IsEqualTo(json);
        var record = rounded ?? throw new InvalidDataException("The accepted arc round must have a portable result.");
        var published = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))
            ?? throw new InvalidDataException("The arc round must survive portable exchange.");
        published.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(published, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length))
            .IsEqualTo((faceCount, edgeCount, vertexCount));
        await Assert.That(result.GetVolume(1e-8)).IsEqualTo(volume).Within(.001);
        foreach (var roundFace in roundFaces)
        {
            if (result.GetFace(roundFace).SurfaceLabel is not TorusFaceLabel band)
                throw new InvalidDataException("The neutral arc round must retain its toroidal support.");
            await Assert.That(band.MinorRadius).IsEqualTo(Radius).Within(1e-12);
            await Assert.That(band.MajorRadius).IsEqualTo(20.5 - Radius).Within(1e-12);
        }
        await Assert.That(NearestEdgeDistance(result, witness)).IsGreaterThan(.1);
        await Assert.That(NearestEdgeDistance(result, continuation)).IsEqualTo(Radius).Within(1e-6);
        await Assert.That(NearestEdgeDistance(result, oldSeam)).IsEqualTo(seamDistance).Within(1e-6);

        var sharedRoundEdges = Enumerable.Range(0, result.Edges.Length).Select(index => new BrepEdgeId(index))
            .Where(edge => result.GetRadialEdgeUses(edge).ToArray().Select(use => use.Face)
                .Distinct().Count(face => roundFaces.Contains(face)) == 2).ToArray();
        await Assert.That(sharedRoundEdges.Length).IsEqualTo(roundFaceCount - 1);
        foreach (var seam in sharedRoundEdges)
        {
            var middle = new Point3d(20.25 + Radius / Math.Sqrt(2), 0, 35.75 + Radius / Math.Sqrt(2));
            var hit = result.ClosestPointOnEdge(seam, middle, PickTolerance);
            await Assert.That(hit?.Distance ?? double.PositiveInfinity).IsEqualTo(0).Within(1e-6);
        }
    }

    private static double NearestEdgeDistance(Brep body, Point3d point) =>
        Enumerable.Range(0, body.Edges.Length)
            .Min(index => body.ClosestPointOnEdge(new(index), point, PickTolerance)?.Distance ?? double.PositiveInfinity);

    private static BrepEdgeId PickEdge(Brep body, Point3d witness) =>
        Enumerable.Range(0, body.Edges.Length).Select(index => new BrepEdgeId(index)).Single(id =>
            body.ClosestPointOnEdge(id, witness, PickTolerance) is { Distance: < PickTolerance });
}
