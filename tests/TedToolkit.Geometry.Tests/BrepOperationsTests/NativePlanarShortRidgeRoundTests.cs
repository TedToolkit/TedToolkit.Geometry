// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the round rows of a_short_ridge_end_rounds_and_chamfers_past_twice_its_length (#22336).

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativePlanarShortRidgeRoundTests
{
    private const double Tolerance = 1e-8;

    [Test]
    [Arguments(30d, 21d, 45d, 20d, 13.5d, 1d)]
    [Arguments(30d, 21d, 45d, 20d, 14d, 1d)]
    [Arguments(30d, 21d, 45d, 20d, 13.6569d, .95d)]
    [Arguments(30d, 21d, 45d, 20d, 13.6569d, 1.05d)]
    [Arguments(30d, 21d, 45d, 20d, 13.6569d, 1.5d)]
    [Arguments(30d, 22d, 45d, 20d, 27.3137d, .95d)]
    [Arguments(30d, 22d, 45d, 20d, 27.3137d, 1.05d)]
    [Arguments(30d, 22d, 45d, 20d, 27.3137d, 1.5d)]
    [Arguments(31d, 17.5d, 34d, 25d, 8.5735d, .95d)]
    [Arguments(31d, 17.5d, 34d, 25d, 8.5735d, 1.05d)]
    [Arguments(31d, 17.5d, 34d, 25d, 8.5735d, 1.5d)]
    [Arguments(31d, 17.5d, 33.5d, 25d, 12.852d, .95d)]
    [Arguments(31d, 17.5d, 33.5d, 25d, 12.852d, 1.05d)]
    [Arguments(31d, 17.5d, 33.5d, 25d, 12.852d, 1.5d)]
    [Arguments(31d, 17.5d, 34.3d, 25d, 5.9939d, .95d)]
    [Arguments(31d, 17.5d, 34.3d, 25d, 5.9939d, 1.05d)]
    [Arguments(31d, 17.5d, 34.3d, 25d, 5.9939d, 1.5d)]
    public async Task Should_round_the_native_short_ridge_on_its_original_oblique_caps(
        double width, double depth, double draft, double height, double cutoff, double factor)
    {
        var radius = cutoff * factor;
        var lean = double.DegreesToRadians(draft);
        var inset = height * Math.Tan(lean);
        var (topWidth, topDepth) = (width - inset, depth - inset);
        var (input, source, guide) = ReadStock(width, depth, draft, height);
        var snapshot = JsonSerializer.Serialize(input);
        var frustum = height / 6 * (4 * width * depth + 4 * topWidth * topDepth + 4 * (width + topWidth) * (depth + topDepth));
        await CheckSolid(source);
        await Assert.That(Math.Abs(source.GetVolume(1e-9) / frustum - 1)).IsLessThan(1e-9);
        await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(input, [new(guide, radius)],
            out var published, out var added, out var refusal)).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
        if (published is null)
            throw new InvalidOperationException("The original oblique caps must cut the continued round.");
        var exchanged = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(published)) ??
            throw new InvalidOperationException("The clipped clocks must survive strict portable exchange.");
        BrepConverter.ValidateRecord(exchanged);
        exchanged.ValidateTopology(requireMatchingTrimParameters: true);
        var rounded = BrepConverter.ToKernel(exchanged, validateTopology: true);
        await CheckSolid(rounded);
        await Assert.That((rounded.Faces.Length, rounded.Edges.Length, rounded.Vertices.Length, rounded.Loops.Length))
            .IsEqualTo((7, 15, 10, 7));
        var cylinder = new BrepFaceId(source.Faces.Length);
        await Assert.That(added.SequenceEqual([cylinder])).IsTrue();
        if (rounded.GetFace(cylinder).SurfaceLabel is not CylinderFaceLabel label)
            throw new InvalidOperationException("The new patch must retain its analytic cylinder.");
        await Assert.That(label.Radius).IsEqualTo(radius);

        var expected = frustum - EndDebit(radius, 2 * topDepth, lean);
        await Assert.That(Math.Abs(rounded.GetVolume(1e-9) / expected - 1)).IsLessThan(1e-9);
        var roundBoundary = rounded.GetFaceEdgeIds(cylinder);
        await Assert.That(roundBoundary.Length).IsEqualTo(4);
        var maximumReach = 0d;
        foreach (var id in roundBoundary)
        {
            await Assert.That(rounded.TryBoundEdgeTrimGap(id, Tolerance, out var gap) && gap <= Tolerance).IsTrue();
            var edge = rounded.GetEdge(id);
            maximumReach = Math.Max(maximumReach, Math.Max(Math.Abs(edge.Curve.Evaluate(edge.Interval.Min).Y),
                Math.Abs(edge.Curve.Evaluate(edge.Interval.Max).Y)));
        }
        var overrun = radius * Math.Tan((Math.PI / 2 - lean) / 2) * Math.Sin(lean);
        await Assert.That(maximumReach).IsEqualTo(topDepth + overrun).Within(1e-12);

        for (var i = 0; i < source.Faces.Length; i++)
            await Assert.That(JsonSerializer.Serialize(exchanged.Faces[i])).IsEqualTo(JsonSerializer.Serialize(input.Faces[i]));
        await CheckHeldClocks(input, source, exchanged, rounded, guide);
    }

    [Test]
    public async Task Should_refuse_a_radius_extending_through_the_short_ridge_stock_atomically()
    {
        var (input, source, guide) = ReadStock(30, 21, 45, 20);
        var snapshot = JsonSerializer.Serialize(input);
        await CheckSolid(source);
        await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(input, [new(guide, 150)],
            out var published, out var added, out var refusal)).IsFalse();
        await Assert.That(published).IsNull();
        await Assert.That(added.IsEmpty).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    [Test]
    public async Task Should_refuse_a_short_ridge_without_one_of_its_original_end_trims()
    {
        var (_, stock, guide) = ReadStock(30, 21, 45, 20);
        var selected = stock.GetEdge(guide);
        var endEdge = Enumerable.Range(0, stock.Edges.Length).Select(i => new BrepEdgeId(i))
            .First(id => id != guide && Touches(stock.GetEdge(id), selected));
        var occurrence = stock.GetRadialEdgeUses(endEdge)[0];
        var loopId = stock.GetFace(occurrence.Face).Loops[occurrence.LoopIndex];
        var loops = stock.Loops.ToArray();
        var original = loops[loopId.Index];
        var trims = Enumerable.Range(0, original.TrimCount).Select(original.GetTrim).ToArray();
        trims[occurrence.TrimIndex] = trims[occurrence.TrimIndex] with { ParameterCurve = null! };
        var replacement = loops[loopId.Index] = new(trims);
        var radial = Enumerable.Range(0, stock.Edges.Length).Select(stock.GetAuthoredRadialUses).ToArray();
        var damaged = new Brep(stock.Vertices.ToArray(), stock.Edges.ToArray(), loops, stock.Faces.ToArray(),
            stock.Shells.ToArray(), stock.Regions.ToArray(), radial, tolerance: stock.Tolerance);
        await Assert.That(damaged.TryBoundEdgeTrimGap(endEdge, Tolerance, out _)).IsTrue();
        await Assert.That(ExactRoundBuilder.TryRoundPlanarShortRidge(damaged, new(guide, 14), Tolerance, default,
            out var declined, out _)).IsFalse();
        await Assert.That(declined).IsNull();
        await Assert.That(damaged.GetLoop(loopId)).IsSameReferenceAs(replacement);
        await Assert.That(damaged.GetEdge(endEdge)).IsEqualTo(stock.GetEdge(endEdge));
    }

    private static async Task CheckHeldClocks(BrepRecord input, Brep source, BrepRecord output, Brep rounded, BrepEdgeId guide)
    {
        var selected = source.GetEdge(guide);
        var clipped = 0;
        for (var i = 0; i < source.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            if (id == guide)
                continue;
            var original = source.GetEdge(id);
            var kept = rounded.GetEdge(id);
            if (!Touches(original, selected))
            {
                await Assert.That(JsonSerializer.Serialize(output.Edges[i] with { Uses = null }))
                    .IsEqualTo(JsonSerializer.Serialize(input.Edges[i] with { Uses = null }));
                continue;
            }

            clipped++;
            var interval = kept.Interval;
            var trimStart = original.StartVertex == selected.StartVertex || original.StartVertex == selected.EndVertex;
            await Assert.That(trimStart
                ? interval.Min > original.Interval.Min && interval.Max == original.Interval.Max
                : interval.Min == original.Interval.Min && interval.Max < original.Interval.Max).IsTrue();
            await Assert.That(rounded.TryBoundEdgeTrimGap(id, Tolerance, out var gap) && gap <= Tolerance).IsTrue();
            var uses = rounded.GetRadialEdgeUses(id).ToArray();
            await Assert.That(uses.Length).IsEqualTo(2);
            foreach (var originalUse in source.GetRadialEdgeUses(id).ToArray())
            {
                var keptUse = uses.Single(use => use.Face == originalUse.Face && use.LoopIndex == originalUse.LoopIndex &&
                    use.IsUpper == originalUse.IsUpper);
                var originalTrim = ReadTrim(source, originalUse);
                var keptTrim = ReadTrim(rounded, keptUse);
                await Assert.That((keptTrim.DomainStart, keptTrim.DomainEnd)).IsEqualTo((interval.Min, interval.Max));
                for (var sample = 0; sample <= 8; sample++)
                {
                    var at = interval.Evaluate(sample / 8d);
                    await Assert.That(kept.Curve.Evaluate(at).OffsetFrom(original.Curve.Evaluate(at)).Length).IsLessThan(1e-12);
                    await Assert.That(keptTrim.Evaluate(at).OffsetFrom(originalTrim.Evaluate(at)).Length).IsLessThan(1e-12);
                }
            }
        }
        await Assert.That(clipped).IsEqualTo(4);
    }

    private static ICurve3d ReadTrim(Brep body, BrepEdgeUseReference occurrence) =>
        body.GetLoop(body.GetFace(occurrence.Face).Loops[occurrence.LoopIndex]).GetTrim(occurrence.TrimIndex).ParameterCurve;

    private static bool Touches(BrepEdge edge, BrepEdge guide) => edge.StartVertex == guide.StartVertex ||
        edge.StartVertex == guide.EndVertex || edge.EndVertex == guide.StartVertex || edge.EndVertex == guide.EndVertex;

    private static async Task CheckSolid(Brep body)
    {
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
    }

    private static (BrepRecord Record, Brep Body, BrepEdgeId Guide) ReadStock(double width, double depth, double draft, double height)
    {
        var corners = new Point3d[] { new(-width, -depth, 0), new(width, -depth, 0), new(width, depth, 0), new(-width, depth, 0) };
        var profile = Enumerable.Range(0, 4).Select(i => (ICurve3d)new LineSegment3d(corners[i], corners[(i + 1) % 4])).ToArray();
        var raw = BrepPrimitives.CreateExtrusion(profile, new(0, 0, 1), height, new ExtrusionDraft(draft), modelTolerance: Tolerance);
        var record = BrepConverter.ToRecordWithRadialUses(raw);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var source = BrepConverter.ToKernel(record, validateTopology: true);
        var x = width - height * Math.Tan(double.DegreesToRadians(draft));
        var guide = source.ClosestEdgeTo(new(x, 0, height))?.Edge ?? throw new InvalidOperationException("The ridge end must remain selectable.");
        return (record, source, guide);
    }

    private static double EndDebit(double radius, double width, double lean)
    {
        var turn = Math.PI / 2 - lean;
        var tangent = radius * Math.Tan(turn / 2);
        var sine = Math.Sin(lean);
        var cosine = Math.Cos(lean);
        var norm = Math.Sqrt((sine - 1) * (sine - 1) + cosine * cosine);
        var bisectorZ = -cosine / norm;
        var offset = radius / Math.Cos(turn / 2);
        var centerX = offset * (sine - 1) / norm;
        var centerZ = offset * bisectorZ;
        var wallZ = -tangent * cosine;
        var topTriangle = Math.Abs(tangent * centerZ) / 2;
        var wallTriangle = Math.Abs(tangent * sine * centerZ - wallZ * centerX) / 2;
        var sector = radius * radius * turn / 2;
        var sectorCenterZ = centerZ - bisectorZ * 2 * radius * Math.Sin(turn / 2) / (3 * turn / 2);
        var firstDepthMoment = -(topTriangle * centerZ + wallTriangle * (wallZ + centerZ)) / 3 + sector * sectorCenterZ;
        return (topTriangle + wallTriangle - sector) * width + 2 * Math.Tan(lean) * firstDepthMoment;
    }
}
