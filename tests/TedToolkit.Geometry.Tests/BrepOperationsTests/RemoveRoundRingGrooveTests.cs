// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class RemoveRoundRingGrooveTests
{
    /// <summary>Restores the pinned round-grooved shaft and retains the extracted half-torus trims.</summary>
    [Test]
    public async Task Should_restore_shaft_and_extract_the_inward_half_meridian()
    {
        var (stock, selected) = CreateStock(inward: true);
        var source = BrepConverter.ToRecordWithRadialUses(stock);
        var canonical = source.CreateCanonicalPart();
        var pick = new BrepFaceId(canonical.SourceFaces.IndexOf(selected.Index));
        var input = BrepConverter.ToKernel(canonical.Record, validateTopology: true);
        var before = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(input));
        await Assert.That((input.Faces.Length, input.Edges.Length, input.Vertices.Length)).IsEqualTo((5, 7, 4));
        await Assert.That(input.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();

        var removed = BrepOperations.RemoveRingGroove(canonical.Record, [pick])
            ?? throw new InvalidOperationException("The pinned inward half-circle groove should close.");
        removed.Body.ValidateTopology(requireMatchingTrimParameters: true);
        removed.History.ValidateCounts(new(removed.Body.Faces.Length, removed.Body.Edges.Length),
            [new(canonical.Record.Faces.Length, canonical.Record.Edges.Length)]);
        var healed = BrepConverter.ToKernel(removed.Body, validateTopology: true);
        await Assert.That((healed.Faces.Length, healed.Edges.Length, healed.Vertices.Length)).IsEqualTo((3, 3, 2));
        await Assert.That(healed.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(healed.CheckOutwardSolid().IsOutward).IsTrue();
        const double stockVolume = 500 * Math.PI;
        await Assert.That(healed.GetVolume(1e-9)).IsEqualTo(stockVolume).Within(1e-6);

        if (!input.TryRemoveRingGroove([pick], out var restored, out var extracted))
            throw new InvalidOperationException("The same inward half-circle patch should close as an extracted solid.");
        await Assert.That((extracted.Faces.Length, extracted.Edges.Length, extracted.Vertices.Length)).IsEqualTo((2, 4, 2));
        await Assert.That(extracted.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(extracted.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(restored.GetVolume(1e-9)).IsEqualTo(stockVolume).Within(1e-6);

        // Pappus's theorem for a half disk of radius 2 centered at shaft radius 5.
        const double featureVolume = 20 * Math.PI * Math.PI - 32 * Math.PI / 3;
        await Assert.That(extracted.GetVolume(1e-9)).IsEqualTo(featureVolume).Within(1e-6);
        await Assert.That(input.GetVolume(1e-9)).IsEqualTo(stockVolume - featureVolume).Within(1e-6);
        await CheckSelectedChart(input, pick, extracted);
        BrepConverter.ToRecordWithRadialUses(extracted).ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(input))).IsEqualTo(before);
    }

    /// <summary>Refuses the opposite half of the same torus while preserving both source rims.</summary>
    [Test]
    public async Task Should_refuse_an_outward_half_meridian_with_the_same_rims()
    {
        var (stock, pick) = CreateStock(inward: false);
        var source = BrepConverter.ToRecordWithRadialUses(stock);
        var saved = JsonSerializer.Serialize(source);
        await Assert.That((stock.Faces.Length, stock.Edges.Length, stock.Vertices.Length)).IsEqualTo((5, 7, 4));
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(stock.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(BrepOperations.RemoveRingGroove(source, [pick])).IsNull();
        var accepted = stock.TryRemoveRingGroove([pick], out var restored, out var extracted);
        await Assert.That(accepted).IsFalse();
        await Assert.That(restored is null && extracted is null).IsTrue();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock))).IsEqualTo(saved);
    }

    private static (Brep Stock, BrepFaceId Selected) CreateStock(bool inward)
    {
        // issue_3218_defeature_limits.rs::both_circles_bound_one_wall_on_a_shaft_frustum_or_bore
        if (!Frame3d.TryCreate(new(5, 0, 10), new(0, 0, -1), new(inward ? -1 : 1, 0, 0), out var frame))
            throw new InvalidOperationException("The pinned meridian frame is orthogonal.");
        var arc = new CircularArc3d(new(frame, 2), 0, Math.PI).ToBSplineCurve();
        BSplineCurve[] meridian =
        [
            Segment(default, new(5, 0, 0)),
            Segment(new(5, 0, 0), new(5, 0, 8)),
            arc,
            Segment(new(5, 0, 12), new(5, 0, 20)),
            Segment(new(5, 0, 20), new(0, 0, 20)),
            Segment(new(0, 0, 20), default),
        ];
        var stock = BrepPrimitives.CreateRotationalSweep(meridian, default, new(0, 0, 1), 360);
        var selected = Enumerable.Range(0, stock.Faces.Length).Single(index =>
            stock.GetFace(new(index)).Surface is { DegreeU: 2, DegreeV: 2, ControlPointCountU: 9, ControlPointCountV: 5 });
        return (stock, new(selected));

        static BSplineCurve Segment(Point3d start, Point3d end) => new LineSegment3d(start, end).ToBSplineCurve();
    }

    private static async Task CheckSelectedChart(Brep input, BrepFaceId pick, Brep extracted)
    {
        var original = input.GetFace(pick);
        var held = extracted.Faces.ToArray().Single(face => ReferenceEquals(face.Surface, original.Surface));
        var sourceLoop = input.GetLoop(original.Loops[0]);
        var keptLoop = extracted.GetLoop(held.Loops[0]);
        await Assert.That((sourceLoop.TrimCount, keptLoop.TrimCount)).IsEqualTo((4, 4));
        for (var i = 0; i < sourceLoop.TrimCount; i++)
        {
            var before = sourceLoop.GetTrim(i);
            var after = keptLoop.GetTrim(i);
            var edge = input.GetEdge(before.Edge!.Value);
            var keptEdge = extracted.GetEdge(after.Edge!.Value);
            await Assert.That(ReferenceEquals(after.ParameterCurve, before.ParameterCurve)).IsTrue();
            await Assert.That(after.IsReversed).IsEqualTo(before.IsReversed);
            await Assert.That(ReferenceEquals(keptEdge.Curve, edge.Curve)).IsTrue();
            await Assert.That(keptEdge.Interval).IsEqualTo(edge.Interval);
        }
    }
}
