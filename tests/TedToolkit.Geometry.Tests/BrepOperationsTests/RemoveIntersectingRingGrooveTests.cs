// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class RemoveIntersectingRingGrooveTests
{
    /// <summary>Restores the #3218 cylinder and cone or two distinct cones with the same interior join.</summary>
    [Test]
    [Arguments("native", 1814d / 3, 3875d / 6, 247d / 6)]
    [Arguments("two-cones", 7928d / 15, 1700d / 3, 572d / 15)]
    public async Task Should_join_the_stationary_supports_at_the_interior_circle(string profile, double inputVolumeOverPi,
        double restoredVolumeOverPi, double extractedVolumeOverPi)
    {
        var (source, picks) = CreateStock(profile);
        var input = BrepConverter.ToKernel(source, validateTopology: true);
        var saved = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(input));
        await CheckInput(input, picks, inputVolumeOverPi);
        var portable = BrepOperations.RemoveRingGroove(source, picks)
            ?? throw new InvalidOperationException("The two stationary supports should meet at radius five and height ten.");
        portable.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(portable.Body, validateTopology: true);
        await Assert.That((restored.Faces.Length, restored.Edges.Length, restored.Vertices.Length)).IsEqualTo((4, 5, 3));
        await Assert.That(restored.GetVolume(1e-9)).IsEqualTo(restoredVolumeOverPi * Math.PI).Within(1e-6);
        var join = await CheckJoin(restored);
        await CheckHistory(portable, source, picks, join);

        if (!input.TryRemoveRingGroove(picks, out var healed, out var extracted))
            throw new InvalidOperationException("Both short support continuations should close the removed groove.");
        await Assert.That((extracted.Faces.Length, extracted.Edges.Length, extracted.Vertices.Length)).IsEqualTo((5, 8, 5));
        await Assert.That(healed.GetVolume(1e-9)).IsEqualTo(restoredVolumeOverPi * Math.PI).Within(1e-6);
        // The short support continuations enclose the same R4 floor.
        await Assert.That(extracted.GetVolume(1e-9)).IsEqualTo(extractedVolumeOverPi * Math.PI).Within(1e-6);
        await CheckJoin(extracted);
        await CheckHeldPcurves(input, picks, extracted);
        BrepConverter.ToRecordWithRadialUses(extracted).ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(input))).IsEqualTo(saved);
    }

    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_require_each_support_to_reach_the_pinned_interior_circle(bool lowerShort)
    {
        // The native cylinder/cone join is at z=10, halfway between the rims at z=8 and 12.
        // Both slant reaches come from the same intersection station in annular.rs::Closure.
        var (record, picks) = CreateStock("native");
        var input = BrepConverter.ToKernel(record, validateTopology: true);
        var saved = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(input));
        var available = lowerShort ? new BrepRingGrooveReach(.25, 10) : new BrepRingGrooveReach(10, .25);
        await Assert.That(input.RemoveRingGroove(picks, available, out var refusal)).IsNull();
        if (refusal is not { } shortfall)
            throw new InvalidOperationException("Each deficient support should report its reach to the interior circle.");
        await Assert.That(shortfall.Available).IsEqualTo(available);
        var sufficient = shortfall.Sufficient;
        await Assert.That(sufficient.Lower).IsGreaterThanOrEqualTo(2d);
        await Assert.That(sufficient.Lower).IsEqualTo(2d).Within(1e-11);
        var upperSlant = 2 * double.Hypot(1, .25);
        await Assert.That(sufficient.Upper).IsGreaterThanOrEqualTo(upperSlant);
        await Assert.That(sufficient.Upper).IsEqualTo(upperSlant).Within(1e-11);

        var below = lowerShort
            ? new BrepRingGrooveReach(Math.BitDecrement(sufficient.Lower), 10)
            : new BrepRingGrooveReach(10, Math.BitDecrement(sufficient.Upper));
        await Assert.That(input.RemoveRingGroove(picks.Reverse().ToArray(), below, out var belowRefusal)).IsNull();
        await Assert.That(belowRefusal).IsEqualTo(new BrepRingGrooveReachRefusal(below, sufficient));

        var restored = input.RemoveRingGroove(picks.Reverse().ToArray(), sufficient, out var retryRefusal);
        await Assert.That(retryRefusal).IsNull();
        if (restored is null)
            throw new InvalidOperationException("The advertised reaches should close the two original wall supports.");
        await Assert.That((restored.Faces.Length, restored.Edges.Length, restored.Vertices.Length)).IsEqualTo((4, 5, 3));
        await Assert.That(restored.GetVolume(1e-9)).IsEqualTo(3875d / 6 * Math.PI).Within(1e-6);
        await CheckJoin(restored);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(input))).IsEqualTo(saved);
    }

    /// <summary>Refuses disjoint supports, a join outside the groove, and a join at the apex.</summary>
    [Test]
    [Arguments("parallel", 552d)]
    [Arguments("outside", 1808d / 3)]
    [Arguments("apex", 1996d / 3)]
    public async Task Should_refuse_without_a_positive_interior_join(string profile, double volumeOverPi)
    {
        var (source, picks) = CreateStock(profile);
        var saved = JsonSerializer.Serialize(source);
        var input = BrepConverter.ToKernel(source, validateTopology: true);
        await CheckInput(input, picks, volumeOverPi);
        await Assert.That(BrepOperations.RemoveRingGroove(source, picks)).IsNull();
        await Assert.That(input.RemoveRingGroove(picks, new(10, 10), out var reachRefusal)).IsNull();
        await Assert.That(reachRefusal).IsNull();
        var success = input.TryRemoveRingGroove(picks, out var restored, out var extracted);
        await Assert.That(success).IsFalse();
        await Assert.That(restored is null && extracted is null).IsTrue();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(saved);
    }

    private static (BrepRecord Body, BrepFaceId[] Picks) CreateStock(string kind)
    {
        // The native and parallel rows reproduce the input meridians in issue_3218_defeature_limits.rs.
        var (lowerStock, lowerContact, floor, upperContact, upperStock) = kind switch
        {
            "native" => (5d, 5d, 4d, 5.5, 7.5),
            "two-cones" => (4d, 4.8, 4d, 5.4, 7d),
            "parallel" => (5d, 5d, 4d, 6d, 6d),
            "outside" => (5d, 5d, 4d, 6d, 7d),
            "apex" => (10d, 2d, 1d, 2d, 10d),
            _ => throw new ArgumentOutOfRangeException(nameof(kind)),
        };
        Point3d[] profile =
        [
            default, new(lowerStock, 0, 0), new(lowerContact, 0, 8), new(floor, 0, 8),
            new(floor, 0, 12), new(upperContact, 0, 12), new(upperStock, 0, 20), new(0, 0, 20), default,
        ];
        var meridian = profile.Zip(profile.Skip(1), (a, b) => new LineSegment3d(a, b).ToBSplineCurve()).ToArray();
        var stock = BrepPrimitives.CreateRotationalSweep(meridian, default, new(0, 0, 1), 360);
        var canonical = BrepConverter.ToRecordWithRadialUses(stock).CreateCanonicalPart();
        var picks = Enumerable.Range(0, stock.Faces.Length).Select(i => new BrepFaceId(i))
            .Where(id => stock.GetFace(id).Surface.ControlPoints.ToArray().All(point => point.Z is >= 7.5 and <= 12.5))
            .Reverse().Select(id => new BrepFaceId(canonical.SourceFaces.IndexOf(id.Index))).ToArray();
        return (canonical.Record, picks);
    }

    private static async Task CheckInput(Brep input, BrepFaceId[] picks, double volumeOverPi)
    {
        await Assert.That((input.Faces.Length, input.Edges.Length, input.Vertices.Length)).IsEqualTo((7, 9, 6));
        await Assert.That(picks.Length).IsEqualTo(3);
        await Assert.That(input.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(input.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(input.GetVolume(1e-9)).IsEqualTo(volumeOverPi * Math.PI).Within(1e-6);
    }

    private static async Task<BrepEdgeId> CheckJoin(Brep result)
    {
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        var join = Enumerable.Range(0, result.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
        {
            var edge = result.GetEdge(id);
            return edge.StartVertex is { } start && edge.EndVertex == start && Math.Abs(result.GetVertex(start).Point.Z - 10) < 1e-9;
        });
        var circle = result.GetEdge(join);
        var radial = result.GetRadialEdgeUses(join).ToArray();
        await Assert.That(radial.Length).IsEqualTo(2);
        await Assert.That(radial[0].Face == radial[1].Face).IsFalse();
        foreach (var fraction in new[] { 0d, .23, .52, .81, 1d })
        {
            var point = circle.Curve.Evaluate(circle.Interval.Evaluate(fraction));
            await Assert.That(point.Z).IsEqualTo(10d).Within(1e-9);
            await Assert.That(double.Hypot(point.X, point.Y)).IsEqualTo(5d).Within(1e-9);
        }
        foreach (var use in radial)
        {
            var face = result.GetFace(use.Face);
            var pcurve = result.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
            await Assert.That((pcurve.DomainStart, pcurve.DomainEnd)).IsEqualTo((circle.Interval.Min, circle.Interval.Max));
            var uv = pcurve.Evaluate(circle.Interval.Evaluate(.37));
            var lifted = face.Surface.Evaluate(uv.X, uv.Y);
            var measured = lifted.TryGetDistance(circle.Curve.Evaluate(circle.Interval.Evaluate(.37)), out var distance);
            await Assert.That(measured && distance.Value + distance.ErrorBound < 1e-9).IsTrue();
        }
        return join;
    }

    private static async Task CheckHistory(BrepHistoryResult result, BrepRecord source, BrepFaceId[] picks, BrepEdgeId join)
    {
        result.History.ValidateCounts(new(result.Body.Faces.Length, result.Body.Edges.Length), [new(source.Faces.Length, source.Edges.Length)]);
        await Assert.That(result.History.Edges[join.Index].Origins.IsEmpty).IsTrue();
        var expected = Enumerable.Range(0, source.Faces.Length).Except(picks.Select(id => id.Index))
            .Select(id => BrepHistoryFaceOrigin.Face(0, id)).ToHashSet();
        for (var i = 0; i < result.History.Faces.Length; i++)
        {
            var face = result.History.Faces[i];
            await Assert.That(face.Change).IsEqualTo(BrepHistoryChange.Kept);
            var origin = face.Origins.Single();
            await Assert.That(expected.Remove(origin)).IsTrue();
            if (result.Body.Faces[i].Loops is [var loop] && result.Body.Loops[loop].Trims is [var trim])
            {
                var original = source.Faces[origin.Index];
                var oldTrim = source.Loops[original.Loops.Single()].Trims.Single();
                var edge = trim.Edge!.Value;
                var oldEdge = oldTrim.Edge!.Value;
                await Assert.That(result.History.Edges[edge].Origins.Single()).IsEqualTo(new BrepHistoryEdgeOrigin.Edge(0, oldEdge));
                await Assert.That(JsonSerializer.Serialize(trim.ParameterCurve)).IsEqualTo(JsonSerializer.Serialize(oldTrim.ParameterCurve));
            }
        }
        await Assert.That(expected.Count).IsEqualTo(0);
    }

    private static async Task CheckHeldPcurves(Brep input, BrepFaceId[] picks, Brep extracted)
    {
        foreach (var pick in picks)
        {
            var original = input.GetFace(pick);
            var retained = extracted.Faces.ToArray().Single(face => ReferenceEquals(face.Surface, original.Surface));
            for (var loop = 0; loop < original.Loops.Length; loop++)
            {
                var before = input.GetLoop(original.Loops[loop]);
                var after = extracted.GetLoop(retained.Loops[loop]);
                await Assert.That(after.TrimCount).IsEqualTo(before.TrimCount);
                for (var trim = 0; trim < before.TrimCount; trim++)
                {
                    var a = before.GetTrim(trim);
                    var b = after.GetTrim(trim);
                    await Assert.That(ReferenceEquals(a.ParameterCurve, b.ParameterCurve) && a.IsReversed == b.IsReversed).IsTrue();
                }
            }
        }
    }
}
