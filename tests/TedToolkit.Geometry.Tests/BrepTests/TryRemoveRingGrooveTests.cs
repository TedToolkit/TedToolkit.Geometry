// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class TryRemoveRingGrooveTests
{
    /// <summary>Restores the stock and closes the removed groove while preserving its source charts, trim occurrences, and edges.</summary>
    [Test]
    [Arguments("square", 4, 4, 500d, 36d)]
    [Arguments("vee", 3, 3, 500d, 56d / 3)]
    [Arguments("bore", 4, 4, 800d, 28d)]
    public async Task Should_return_the_restored_stock_and_outward_extracted_groove(string groove, int faceCount,
        int vertexCount, double restoredVolumeOverPi, double featureVolumeOverPi)
    {
        var (source, selected, areaOverPi) = CreateStock(groove);
        var saved = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source));

        await Assert.That(selected.Length).IsEqualTo(faceCount - 1);
        var accepted = source.TryRemoveRingGroove(selected.Reverse().ToArray(), out var restored, out var extracted);
        if (!accepted || restored is null || extracted is null)
            throw new InvalidOperationException("The complete annular groove should be removed and extracted.");

        await Assert.That((extracted.Faces.Length, extracted.Edges.Length, extracted.Vertices.Length))
            .IsEqualTo((faceCount, 6, vertexCount));
        await Assert.That(extracted.IsManifoldSolid).IsTrue();
        await Assert.That(extracted.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(extracted.CheckOutwardSolid().IsOutward).IsTrue();
        var featureVolume = extracted.GetVolume(1e-9);
        await Assert.That(featureVolume).IsEqualTo(featureVolumeOverPi * Math.PI).Within(1e-6);
        await Assert.That(extracted.GetSurfaceArea(1e-9)).IsEqualTo(areaOverPi * Math.PI).Within(1e-6);
        var restoredVolume = restored.GetVolume(1e-9);
        await Assert.That(restoredVolume).IsEqualTo(restoredVolumeOverPi * Math.PI).Within(1e-6);
        await Assert.That(restored.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(restored.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(restoredVolume - featureVolume).IsEqualTo(source.GetVolume(1e-9)).Within(1e-6);

        foreach (var id in selected)
            await CheckHeldFace(source, id, extracted);

        var record = BrepConverter.ToRecordWithRadialUses(extracted);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var roundTrip = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(roundTrip.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(roundTrip.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(roundTrip.GetVolume(1e-9)).IsEqualTo(featureVolumeOverPi * Math.PI).Within(1e-6);

        var incomplete = source.TryRemoveRingGroove([selected[0]], out var rejectedStock, out var rejectedFeature);
        await Assert.That(incomplete).IsFalse();
        await Assert.That(rejectedStock is null && rejectedFeature is null).IsTrue();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(saved);
    }

    /// <summary>Reports the sufficient reaches measured from the two cylindrical rims in the native square-groove case.</summary>
    [Test]
    [Arguments(0.25, 0.25, 2d, 2d)]
    [Arguments(0.25, 1.25, 1.5, 2.5)]
    public async Task Should_report_sufficient_shaft_reaches_and_accept_retry(double lower, double upper,
        double sufficientLower, double sufficientUpper)
    {
        // issue_3218_defeature_limits.rs::ring_grooves::supports_that_cannot_reach_each_other_leave_the_groove_unchanged
        var (source, selected, _) = CreateStock("square");
        var saved = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source));
        var available = new BrepRingGrooveReach(lower, upper);

        var rejected = source.RemoveRingGroove(selected.Reverse().ToArray(), available, out var refusal);
        await Assert.That(rejected).IsNull();
        if (refusal is not { } shortfall)
            throw new InvalidOperationException("The short reaches should report their sufficient values.");
        await Assert.That(shortfall.Available).IsEqualTo(available);
        await Assert.That(shortfall.Sufficient).IsEqualTo(new BrepRingGrooveReach(sufficientLower, sufficientUpper));
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(source.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(source.GetVolume(1e-9)).IsEqualTo(464 * Math.PI).Within(1e-6);

        var restored = source.RemoveRingGroove(selected, shortfall.Sufficient, out var retryRefusal);
        await Assert.That(retryRefusal).IsNull();
        if (restored is null)
            throw new InvalidOperationException("The reported reaches should close the groove.");
        await Assert.That(restored.Faces.Length).IsEqualTo(3);
        await Assert.That(restored.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(restored.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(restored.GetVolume(1e-9)).IsEqualTo(500 * Math.PI).Within(1e-6);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(saved);
    }

    [Test]
    public async Task Should_round_a_sufficient_reach_outward_when_even_sharing_rounds_short()
    {
        var (source, selected, _) = CreateStock("square");
        var available = new BrepRingGrooveReach(0.001, 0.002);
        var halfMissing = 0.5 * (4 - (available.Lower + available.Upper));
        var roundedShort = new BrepRingGrooveReach(available.Lower + halfMissing, available.Upper + halfMissing);

        await Assert.That(source.RemoveRingGroove(selected, roundedShort, out _)).IsNull();
        await Assert.That(source.RemoveRingGroove(selected, available, out var refusal)).IsNull();
        if (refusal is not { } shortfall)
            throw new InvalidOperationException("The short reaches should report a representable retry.");
        await Assert.That(shortfall.Sufficient.Lower).IsEqualTo(roundedShort.Lower);
        await Assert.That(shortfall.Sufficient.Upper > roundedShort.Upper).IsTrue();
        await Assert.That(source.RemoveRingGroove(selected, shortfall.Sufficient, out var retryRefusal)).IsNotNull();
        await Assert.That(retryRefusal).IsNull();
    }

    [Test]
    public async Task Should_measure_reach_along_the_taper_and_accept_the_sufficient_retry()
    {
        // SolidCore issue_3218_defeature_limits.rs::ring_grooves, the TAPERED witness.
        var (source, selected, _) = CreateStock("tapered");
        var saved = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source));
        var slantScale = double.Hypot(1, .1);
        var available = new BrepRingGrooveReach(.001, .003);

        await Assert.That(source.RemoveRingGroove(selected.Reverse().ToArray(), available, out var refusal)).IsNull();
        if (refusal is not { } shortfall)
            throw new InvalidOperationException("The short reaches on the taper should report sufficient slant lengths.");
        await Assert.That(shortfall.Available).IsEqualTo(available);
        var sufficientAxial = shortfall.Sufficient.Lower / slantScale + shortfall.Sufficient.Upper / slantScale;
        await Assert.That(sufficientAxial).IsGreaterThanOrEqualTo(4d);
        await Assert.That(sufficientAxial).IsEqualTo(4d).Within(1e-12);
        await Assert.That(shortfall.Sufficient.Upper - shortfall.Sufficient.Lower).IsEqualTo(.002).Within(1e-12);
        await Assert.That(source.RemoveRingGroove(selected, new(2, 2), out var shortAxial)).IsNull();
        await Assert.That(shortAxial.HasValue).IsTrue();

        var restored = source.RemoveRingGroove(selected, shortfall.Sufficient, out var retryRefusal);
        if (restored is null)
            throw new InvalidOperationException("The reported reach must restore the certified shared cone.");
        await Assert.That(retryRefusal).IsNull();
        await Assert.That(restored.Faces.Length).IsEqualTo(3);
        await Assert.That(restored.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(restored.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(restored.GetVolume(1e-9)).IsEqualTo(2180d / 3 * Math.PI).Within(1e-6);
        var atEquality = source.RemoveRingGroove(selected, new(2 * slantScale, 2 * slantScale), out var equalityRefusal);
        await Assert.That(equalityRefusal).IsNull();
        await Assert.That(atEquality).IsNotNull();
        await Assert.That(source.GetVolume(1e-9)).IsEqualTo(2048d / 3 * Math.PI).Within(1e-6);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(saved);
    }

    [Test]
    public async Task Should_preserve_the_automatic_reach_route_for_other_grooves()
    {
        var (source, selected, _) = CreateStock("vee");

        await Assert.That(source.RemoveRingGroove(selected, new(4, 4), out var refusal)).IsNull();
        await Assert.That(refusal).IsNull();
        await Assert.That(source.RemoveRingGroove(selected)).IsNotNull();
    }

    private static (Brep Source, BrepFaceId[] Selected, double AreaOverPi) CreateStock(string groove)
    {
        // Source-constructed issue_3218_defeature_limits.rs::ring_grooves. Native checks the square's
        // extracted volume. The other measures follow from the same revolved meridians.
        (Point3d[] Meridian, double AreaOverPi) profile = groove switch
        {
            "square" => ([default, new(5, 0, 0), new(5, 0, 8), new(4, 0, 8), new(4, 0, 12),
                new(5, 0, 12), new(5, 0, 20), new(0, 0, 20), default], 90),
            "vee" => ([default, new(5, 0, 0), new(5, 0, 8), new(4, 0, 10), new(5, 0, 12),
                new(5, 0, 20), new(0, 0, 20), default], 40 + 18 * Math.Sqrt(5)),
            "bore" => ([new(7, 0, 0), new(7, 0, 20), new(3, 0, 20), new(3, 0, 12), new(4, 0, 12),
                new(4, 0, 8), new(3, 0, 8), new(3, 0, 0), new(7, 0, 0)], 70),
            "tapered" => ([default, new(5, 0, 0), new(5.8, 0, 8), new(4.8, 0, 8), new(5.2, 0, 12),
                new(6.2, 0, 12), new(7, 0, 20), new(0, 0, 20), default], 22 + 88 * double.Hypot(1, .1)),
            _ => throw new ArgumentOutOfRangeException(nameof(groove)),
        };
        var meridian = profile.Meridian;
        var curves = meridian.Zip(meridian.Skip(1), (from, to) => new LineSegment3d(from, to).ToBSplineCurve()).ToArray();
        var solid = BrepPrimitives.CreateRotationalSweep(curves, default, new(0, 0, 1), 360);
        var source = BrepConverter.ToKernel(BrepConverter.ToRecordWithRadialUses(solid), validateTopology: true);
        var selected = Enumerable.Range(0, source.Faces.Length).Select(index => new BrepFaceId(index)).Where(id =>
            source.GetFace(id).Surface.ControlPoints.ToArray().All(point => point.Z is >= 7.5 and <= 12.5)).ToArray();
        return (source, selected, profile.AreaOverPi);
    }

    private static async Task CheckHeldFace(Brep source, BrepFaceId id, Brep extracted)
    {
        var before = source.GetFace(id);
        var after = extracted.Faces.ToArray().Single(face => ReferenceEquals(face.Surface, before.Surface));
        await Assert.That(after.ModeledDomain).IsEqualTo(before.ModeledDomain);
        await Assert.That(after.FirstSideIsReversed).IsEqualTo(before.FirstSideIsReversed);
        await Assert.That(after.Tolerance).IsEqualTo(before.Tolerance);
        await Assert.That(after.Loops.Length).IsEqualTo(before.Loops.Length);

        for (var i = 0; i < before.Loops.Length; i++)
        {
            var original = source.GetLoop(before.Loops[i]);
            var retained = extracted.GetLoop(after.Loops[i]);
            await Assert.That(retained.TrimCount).IsEqualTo(original.TrimCount);
            for (var j = 0; j < original.TrimCount; j++)
            {
                var first = original.GetTrim(j);
                var second = retained.GetTrim(j);
                await Assert.That(ReferenceEquals(second.ParameterCurve, first.ParameterCurve)).IsTrue();
                await Assert.That(second.IsReversed).IsEqualTo(first.IsReversed);
                var edge = source.GetEdge(first.Edge!.Value);
                var held = extracted.GetEdge(second.Edge!.Value);
                await Assert.That(ReferenceEquals(held.Curve, edge.Curve)).IsTrue();
                await Assert.That(held.Interval).IsEqualTo(edge.Interval);
                await Assert.That(held.Tolerance).IsEqualTo(edge.Tolerance);
                await Assert.That(extracted.GetVertex(held.StartVertex!.Value)).IsEqualTo(source.GetVertex(edge.StartVertex!.Value));
                await Assert.That(extracted.GetVertex(held.EndVertex!.Value)).IsEqualTo(source.GetVertex(edge.EndVertex!.Value));
            }
        }
    }
}
