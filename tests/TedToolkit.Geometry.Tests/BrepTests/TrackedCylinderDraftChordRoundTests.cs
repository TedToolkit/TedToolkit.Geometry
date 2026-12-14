// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the chord in solidcore-ops/src/offset/tests.rs::a_drafted_cylinder_flat_keeps_the_top_edge_for_a_later_fillet.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class TrackedCylinderDraftChordRoundTests
{
    private const double PickTolerance = 1e-8;
    private const double Radius = .25;

    [Test]
    [Arguments(14.78)]
    [Arguments(14.79)]
    [Arguments(20d)]
    public async Task Should_round_the_tracked_neutral_chord_on_a_reopened_body(double degrees)
    {
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 20.5, 36);
        var cutter = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-30, 11, -5)), 60, 20, 50);
        var source = Brep.Boolean(cylinder, cutter, BrepBooleanOperation.Difference);
        var flat = Enumerable.Range(0, source.Faces.Length).Select(index => new BrepFaceId(index)).Single(id =>
        {
            var bounds = source.GetFaceBounds(id, BrepBoundsMode.Tight);
            return Math.Abs(bounds.Min.Y - 11) < PickTolerance && Math.Abs(bounds.Max.Y - 11) < PickTolerance;
        });
        var chord = new Point3d(0, 11, 36);
        var original = PickEdge(source, chord);
        var input = BrepConverter.ToRecordWithRadialUses(source);
        var draft = new SurfaceDraft(new(new(0, 0, 36), new(0, 0, 1)), new(0, 0, 1), degrees * Math.PI / 180);
        var edit = BrepOperations.DraftFacesWithHistory(input, [flat], SurfaceConverter.ToRecord(draft));

        var json = JsonSerializer.Serialize(edit.Body);
        var reopened = JsonSerializer.Deserialize<BrepRecord>(json)
            ?? throw new InvalidDataException("The drafted cylinder must survive portable exchange.");
        reopened.ValidateTopology(requireMatchingTrimParameters: true);
        var drafted = BrepConverter.ToKernel(reopened, validateTopology: true);
        var selected = PickEdge(drafted, chord);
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
        await Assert.That(roundFaces.Length).IsEqualTo(1);
        await Assert.That(JsonSerializer.Serialize(reopened)).IsEqualTo(json);
        var record = rounded ?? throw new InvalidDataException("The accepted round must have a portable result.");
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        if (result.GetFace(roundFaces[0]).SurfaceLabel is not CylinderFaceLabel band)
            throw new InvalidDataException("The straight chord round must retain its cylindrical support.");
        await Assert.That(band.Radius).IsEqualTo(Radius).Within(1e-12);
        await AssertNeutralRimClocks(drafted, reopened, record, selected, chord.Z);
    }

    private static async Task AssertNeutralRimClocks(Brep drafted, BrepRecord before, BrepRecord after,
        BrepEdgeId selected, double neutralHeight)
    {
        var neutral = drafted.GetRadialEdgeUses(selected).ToArray().Select(use => use.Face).Single(id =>
        {
            var bounds = drafted.GetFaceBounds(id, BrepBoundsMode.Tight);
            return Math.Abs(bounds.Min.Z - neutralHeight) < PickTolerance && Math.Abs(bounds.Max.Z - neutralHeight) < PickTolerance;
        });
        var guide = before.Edges[selected.Index];
        var rimEdges = drafted.GetFaceEdgeIds(neutral).Where(id => id != selected &&
            (TouchesGuide(before.Edges[id.Index].StartVertex) || TouchesGuide(before.Edges[id.Index].EndVertex)) &&
            drafted.GetRadialEdgeUses(id).ToArray().Any(use => drafted.GetFace(use.Face).SurfaceLabel is CylinderFaceLabel)).ToArray();
        await Assert.That(rimEdges.Length).IsEqualTo(2);

        foreach (var id in rimEdges)
        {
            var original = before.Edges[id.Index];
            var carrier = JsonSerializer.Serialize(original.Curve);
            var matches = after.Edges.Where(edge => original.Start <= edge.Start && edge.Start < edge.End && edge.End <= original.End &&
                JsonSerializer.Serialize(edge.Curve) == carrier).ToArray();
            await Assert.That(matches.Length).IsEqualTo(1).Because($"rim {id.Index} must keep its authored curve and clock");

            var kept = matches.Single();
            await Assert.That(kept.IsRayTraversalReversed).IsEqualTo(original.IsRayTraversalReversed);
            await Assert.That(kept.End - kept.Start).IsLessThan(original.End - original.Start);
            await Assert.That(kept.Start > original.Start).IsEqualTo(TouchesGuide(original.StartVertex));
            await Assert.That(kept.End < original.End).IsEqualTo(TouchesGuide(original.EndVertex));
        }

        bool TouchesGuide(int? vertex) => vertex is { } endpoint && (endpoint == guide.StartVertex || endpoint == guide.EndVertex);
    }

    private static BrepEdgeId PickEdge(Brep body, Point3d witness) =>
        Enumerable.Range(0, body.Edges.Length).Select(index => new BrepEdgeId(index)).Single(id =>
            body.ClosestPointOnEdge(id, witness, PickTolerance) is { Distance: < PickTolerance });
}
