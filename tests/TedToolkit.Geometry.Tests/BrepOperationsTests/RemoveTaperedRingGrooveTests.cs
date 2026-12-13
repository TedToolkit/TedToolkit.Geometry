// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class RemoveTaperedRingGrooveTests
{
    /// <summary>Restores the pinned #3218 tapered shaft and a varied-depth groove on the same positive cone.</summary>
    [Test]
    [Arguments(5.2, 44d)]
    [Arguments(5.0, 48d)]
    public async Task Should_close_long_and_short_bands_on_the_shared_cone(double upperFloorRadius, double featureVolumeOverPi)
    {
        var (source, picks) = CreateTaperedStock(crossApex: false, upperFloorRadius);
        var input = BrepConverter.ToKernel(source, validateTopology: true);
        var saved = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(input));
        await CheckInput(input, picks, 2180d / 3 - featureVolumeOverPi);

        var portable = BrepOperations.RemoveRingGroove(source, picks)
            ?? throw new InvalidOperationException("The stationary bands share a positive conical generator.");
        portable.Body.ValidateTopology(requireMatchingTrimParameters: true);
        portable.History.ValidateCounts(new(portable.Body.Faces.Length, portable.Body.Edges.Length),
            [new(source.Faces.Length, source.Edges.Length)]);
        var merged = portable.History.Faces.Single(face => face.Change == BrepHistoryChange.Merged);
        await Assert.That(merged.Origins.Length).IsEqualTo(2);
        var healed = BrepConverter.ToKernel(portable.Body, validateTopology: true);
        await Assert.That((healed.Faces.Length, healed.Edges.Length, healed.Vertices.Length)).IsEqualTo((3, 3, 2));
        await Assert.That(healed.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(healed.CheckOutwardSolid().IsOutward).IsTrue();
        const double restoredVolume = 2180 * Math.PI / 3;
        await Assert.That(healed.GetVolume(1e-9)).IsEqualTo(restoredVolume).Within(1e-6);
        var wall = healed.Faces.ToArray().Single(face => face.Surface is { DegreeU: 2, DegreeV: 1 });
        await CheckConeChart(wall.Surface, 0, 20);

        if (!input.TryRemoveRingGroove(picks, out var restored, out var extracted))
            throw new InvalidOperationException("The short cone patch should close the selected groove.");
        await Assert.That((extracted.Faces.Length, extracted.Edges.Length, extracted.Vertices.Length)).IsEqualTo((4, 6, 4));
        await Assert.That(extracted.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(extracted.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(restored.GetVolume(1e-9)).IsEqualTo(restoredVolume).Within(1e-6);
        // Integrate the difference of the stock and floor squared radii over [8, 12].
        await Assert.That(extracted.GetVolume(1e-9)).IsEqualTo(featureVolumeOverPi * Math.PI).Within(1e-6);
        var originals = picks.Select(id => input.GetFace(id).Surface).ToArray();
        var patch = extracted.Faces.ToArray().Single(face => originals.All(surface => !ReferenceEquals(face.Surface, surface)));
        await CheckConeChart(patch.Surface, 8, 12);
        foreach (var id in picks)
            await CheckHeldChart(input, id, extracted);
        BrepConverter.ToRecordWithRadialUses(extracted).ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(input))).IsEqualTo(saved);
    }

    /// <summary>Refuses two stationary bands on opposite nappes of the same double cone.</summary>
    [Test]
    public async Task Should_refuse_a_shared_implicit_when_its_signed_radius_crosses_the_apex()
    {
        var (source, picks) = CreateTaperedStock(crossApex: true);
        var saved = JsonSerializer.Serialize(source);
        var input = BrepConverter.ToKernel(source, validateTopology: true);
        await CheckInput(input, picks, 1996d / 3);
        await Assert.That(BrepOperations.RemoveRingGroove(source, picks)).IsNull();
        var accepted = input.TryRemoveRingGroove(picks, out var restored, out var extracted);
        await Assert.That(accepted).IsFalse();
        await Assert.That(restored is null && extracted is null).IsTrue();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(saved);
    }

    private static (BrepRecord Record, BrepFaceId[] Picks) CreateTaperedStock(bool crossApex, double upperFloorRadius = 5.2)
    {
        Point3d[] native =
        [
            default, new(5, 0, 0), new(5.8, 0, 8), new(4.8, 0, 8), new(upperFloorRadius, 0, 12),
            new(6.2, 0, 12), new(7, 0, 20), new(0, 0, 20), default,
        ];
        Point3d[] doubleCone =
        [
            default, new(10, 0, 0), new(2, 0, 8), new(1, 0, 8), new(1, 0, 12),
            new(2, 0, 12), new(10, 0, 20), new(0, 0, 20), default,
        ];
        var profile = crossApex ? doubleCone : native;
        var meridian = profile.Zip(profile.Skip(1), (a, b) => new LineSegment3d(a, b).ToBSplineCurve()).ToArray();
        var stock = BrepPrimitives.CreateRotationalSweep(meridian, default, new(0, 0, 1), 360);
        var selected = Enumerable.Range(0, stock.Faces.Length).Select(i => new BrepFaceId(i)).Where(id =>
            stock.GetFace(id).Surface.ControlPoints.ToArray().All(point => point.Z is >= 7.5 and <= 12.5)).ToArray();
        var canonical = BrepConverter.ToRecordWithRadialUses(stock).CreateCanonicalPart();
        var picks = selected.Reverse().Select(id => new BrepFaceId(canonical.SourceFaces.IndexOf(id.Index))).ToArray();
        return (canonical.Record, picks);
    }

    private static async Task CheckInput(Brep body, BrepFaceId[] picks, double volumeOverPi)
    {
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length)).IsEqualTo((7, 9, 6, 9));
        await Assert.That(picks.Length).IsEqualTo(3);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(volumeOverPi * Math.PI).Within(1e-6);
    }

    private static async Task CheckConeChart(BSplineSurface chart, double lower, double upper)
    {
        var bounds = chart.ActiveSurfaceBounds;
        var u = bounds.U.Evaluate(.3);
        var start = chart.Evaluate(u, bounds.V.Min);
        var end = chart.Evaluate(u, bounds.V.Max);
        await Assert.That(Math.Min(start.Z, end.Z)).IsEqualTo(lower).Within(1e-9);
        await Assert.That(Math.Max(start.Z, end.Z)).IsEqualTo(upper).Within(1e-9);
        foreach (var v in new[] { bounds.V.Min, bounds.V.Evaluate(.4), bounds.V.Max })
        {
            var point = chart.Evaluate(u, v);
            await Assert.That(double.Hypot(point.X, point.Y)).IsEqualTo(5 + .1 * point.Z).Within(1e-9);
        }
    }

    private static async Task CheckHeldChart(Brep input, BrepFaceId id, Brep extracted)
    {
        var original = input.GetFace(id);
        var held = extracted.Faces.ToArray().Single(face => ReferenceEquals(face.Surface, original.Surface));
        await Assert.That(held.Loops.Length).IsEqualTo(original.Loops.Length);
        for (var i = 0; i < original.Loops.Length; i++)
        {
            var before = input.GetLoop(original.Loops[i]);
            var after = extracted.GetLoop(held.Loops[i]);
            await Assert.That(after.TrimCount).IsEqualTo(before.TrimCount);
            for (var j = 0; j < before.TrimCount; j++)
            {
                var trim = before.GetTrim(j);
                var keptTrim = after.GetTrim(j);
                var edge = input.GetEdge(trim.Edge!.Value);
                var keptEdge = extracted.GetEdge(keptTrim.Edge!.Value);
                await Assert.That(ReferenceEquals(keptTrim.ParameterCurve, trim.ParameterCurve)).IsTrue();
                await Assert.That(keptTrim.IsReversed).IsEqualTo(trim.IsReversed);
                await Assert.That(ReferenceEquals(keptEdge.Curve, edge.Curve)).IsTrue();
                await Assert.That(keptEdge.Interval).IsEqualTo(edge.Interval);
            }
        }
    }
}
