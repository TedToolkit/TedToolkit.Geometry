// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the independent cap round on the archived short-rib cone from SolidCore #19724.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeShortRibConicalRimRoundTests
{
    private const double Tolerance = 1e-8;
    private const double Radius = 2;

    [Test]
    public async Task Should_round_the_far_closed_cone_rim_without_moving_the_attached_short_rib()
    {
        var original = ReadStrict(await ReadArchivedBrep());
        var stock = BrepConverter.ToRecordWithRadialUses(original);
        var before = JsonSerializer.Serialize(stock);
        await Assert.That(original.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(original.CheckOutwardSolid().IsOutward).IsTrue();
        var rim = PickOriginalRim(original);
        await Assert.That(rim.Index).IsEqualTo(9);
        if (!ExactRoundBuilder.TryInsertCircularRound(original, rim, Radius, out var circular, out var circularId, Tolerance) ||
            !ExactRoundBuilder.TryInsertClosedRound(original, rim, Radius, Tolerance, out var closed, out var closedId))
            throw new InvalidOperationException("Both circular entry points must accept the independent native rim.");

        await Assert.That(circularId.Index).IsEqualTo(8);
        await Assert.That(closedId).IsEqualTo(circularId);
        var record = BrepConverter.ToRecordWithRadialUses(circular);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(closed)))
            .IsEqualTo(JsonSerializer.Serialize(record));
        var result = ReadStrict(record);
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length, result.Loops.Length)).IsEqualTo((9, 17, 11, 10));
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(result.GetFace(circularId).SurfaceLabel is TorusFaceLabel { MinorRadius: Radius }).IsTrue();
        await Assert.That(original.GetVolume(1e-8) - result.GetVolume(1e-8)).IsEqualTo(MeridianRoundDebit()).Within(2e-5);

        await CheckHeldConicalWindow(stock, record, original, result);
        foreach (var index in new[] { 9, 15, 16 })
        {
            var id = new BrepEdgeId(index);
            await Assert.That(result.GetRadialEdgeUses(id).Length).IsEqualTo(2);
            await Assert.That(result.TryBoundEdgeTrimGap(id, Tolerance, out var bound) && bound <= Tolerance).IsTrue();
        }

        await CheckMaterial(original, new(.01, 0, 23.5), false);
        await CheckMaterial(result, new(.01, 0, 23.5), true);
        await CheckMaterial(result, new(.05, 0, 22), false);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(original))).IsEqualTo(before);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_publish_the_same_far_rim_through_both_portable_selections(bool reexport)
    {
        var native = await ReadArchivedBrep();
        var original = ReadStrict(native);
        var source = reexport ? BrepConverter.ToRecordWithRadialUses(original) : native;
        var snapshot = JsonSerializer.Serialize(source);
        var rim = PickOriginalRim(original);
        BrepEdgeRound[] selected = [new(rim, Radius)];
        if (!ExactRoundBuilder.TryInsertCircularRound(original, rim, Radius, out var expected, out var face, Tolerance) ||
            !BrepOperations.TryRoundSelectedEdges(source, selected, out var ordinary, out var ordinaryFaces) ||
            !BrepOperations.TryRoundSelectedEdgesWithRefusal(source, selected, out var detailed, out var detailedFaces, out var refusal))
            throw new InvalidOperationException("Both portable selections must publish the independent native rim.");

        var target = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(expected));
        await Assert.That(JsonSerializer.Serialize(ordinary)).IsEqualTo(target);
        await Assert.That(JsonSerializer.Serialize(detailed)).IsEqualTo(target);
        await Assert.That(ordinaryFaces.Length).IsEqualTo(1);
        await Assert.That(ordinaryFaces[0]).IsEqualTo(face);
        await Assert.That(detailedFaces.SequenceEqual(ordinaryFaces)).IsTrue();
        await Assert.That(refusal).IsNull();
        var restored = ReadStrict(detailed);
        await Assert.That(restored.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(restored.CheckOutwardSolid().IsOutward).IsTrue();
        var overrun = BrepOperations.TryRoundSelectedEdgesWithRefusal(source, [new(rim, 25)], out var absent, out var added, out _);
        await Assert.That(overrun).IsFalse();
        await Assert.That(absent).IsNull();
        await Assert.That(added.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);
    }

    [Test]
    public async Task Should_refuse_when_a_larger_rim_round_reaches_the_original_rib_window()
    {
        var stock = await ReadArchivedBrep();
        var original = ReadStrict(stock);
        var before = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(original));
        var accepted = ExactRoundBuilder.TryInsertCircularRound(original, PickOriginalRim(original), 25,
            out var result, out _, Tolerance);
        await Assert.That(accepted).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(original))).IsEqualTo(before);
    }

    [Test]
    public async Task Should_keep_the_existing_round_on_a_complete_frustum_without_a_rib()
    {
        Point3d[] points = [default, new(0, 0, -24), new(48, 0, -36), new(48, 0, 0)];
        var profile = Enumerable.Range(0, points.Length)
            .Select(i => new LineSegment3d(points[i], points[(i + 1) % points.Length]).ToBSplineCurve()).ToArray();
        var original = BrepPrimitives.CreateRotationalSweep(profile, default, new(1, 0, 0), 360, capEnds: true);
        var rim = PickOriginalRim(original);
        if (!ExactRoundBuilder.TryInsertCircularRound(original, rim, Radius, out var rounded, out var face, Tolerance) ||
            !ExactRoundBuilder.TryInsertClosedRound(original, rim, Radius, Tolerance, out var closed, out var otherFace))
            throw new InvalidOperationException("A full conical wall without the rib opening should continue to round normally.");
        var record = BrepConverter.ToRecordWithRadialUses(rounded);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(closed))).IsEqualTo(JsonSerializer.Serialize(record));
        var result = ReadStrict(record);
        await Assert.That(original.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(otherFace).IsEqualTo(face);
        await Assert.That(face.Index).IsEqualTo(3);
        await Assert.That(result.GetFace(face).SurfaceLabel is TorusFaceLabel { MinorRadius: Radius }).IsTrue();
        await Assert.That(original.GetVolume(1e-8) - result.GetVolume(1e-8)).IsEqualTo(MeridianRoundDebit()).Within(2e-5);
        await Assert.That(result.GetVertex(new(1)).Tolerance).IsEqualTo(original.GetVertex(new(1)).Tolerance);
        foreach (var index in new[] { 0, 2 })
            await Assert.That(result.GetVertex(new(index)).Tolerance is > 0 and < 1e-12).IsTrue();
        foreach (var index in new[] { 1, 3, 4 })
            await Assert.That(result.TryBoundEdgeTrimGap(new(index), Tolerance, out var lift) && lift <= Tolerance).IsTrue();
    }

    private static async Task CheckHeldConicalWindow(BrepRecord stock, BrepRecord record, Brep original, Brep result)
    {
        BrepEdgeId seam = new(7);
        BrepFaceId cone = new(2);
        var oldEdge = original.GetEdge(seam);
        var oldCone = original.GetFace(cone);
        var trimmed = result.GetEdge(seam);
        var clippedCone = result.GetFace(cone);
        await Assert.That(trimmed.Interval.Min).IsEqualTo(oldEdge.Interval.Min);
        await Assert.That(trimmed.Interval.Max).IsEqualTo(46.485071250072664).Within(1e-10);
        await Assert.That(JsonSerializer.Serialize(record.Edges[seam.Index].Curve))
            .IsEqualTo(JsonSerializer.Serialize(stock.Edges[seam.Index].Curve));
        await Assert.That(JsonSerializer.Serialize(record.Faces[cone.Index].Surface))
            .IsEqualTo(JsonSerializer.Serialize(stock.Faces[cone.Index].Surface));
        if (clippedCone.ModeledDomain is not { } chart || oldCone.ModeledDomain is not { } originalChart)
            throw new InvalidOperationException("Both the original and retained conical charts must have axial extents.");
        await Assert.That(oldEdge.Interval.Max).IsEqualTo(Math.BitIncrement(originalChart.V.Max));
        await Assert.That(chart.V.Max).IsEqualTo(46.485071250072664).Within(1e-10);
        await Assert.That(trimmed.Interval.Max).IsEqualTo(oldEdge.Interval.Evaluate(
            (chart.V.Max - originalChart.V.Min) / originalChart.V.Length));
        var outer = stock.Faces[cone.Index].Loops[0];
        foreach (var slot in new[] { 0, 2 })
        {
            var previous = stock.Loops[outer].Trims[slot];
            var current = record.Loops[outer].Trims[slot];
            await Assert.That(current.Edge == seam.Index && current.IsReversed == previous.IsReversed).IsTrue();
            await Assert.That(current.ParameterInterval is { } interval && interval.Start == trimmed.Interval.Min &&
                interval.End == trimmed.Interval.Max).IsTrue();
            await Assert.That(JsonSerializer.Serialize(current.ParameterCurve)).IsEqualTo(JsonSerializer.Serialize(previous.ParameterCurve));

            var retainedU = slot == 0 ? 0 : 1;
            var originalUv = original.GetLoop(new(outer)).GetTrim(slot).ParameterCurve ??
                throw new InvalidOperationException("The native conical seam must retain both original UV bases.");
            await Assert.That(originalUv.Evaluate(trimmed.Interval.Max).Y).IsEqualTo(chart.V.Max);
            var iso = oldCone.NurbsForm.CreateIsoCurveAtU(retainedU).Reparameterize(oldEdge.Interval);
            if (trimmed.Curve is not BSplineCurve spatial)
                throw new InvalidOperationException("The old straight spline meridian must retain its spatial carrier.");
            await Assert.That(CurveGapQueries.TryProveSplineCorrespondence(spatial, iso, trimmed.Interval, Tolerance,
                default, out var bound) && bound <= Tolerance).IsTrue();
        }
        for (var i = 0; i < stock.Loops.Length; i++)
            if (i is not (2 or 4))
                await Assert.That(JsonSerializer.Serialize(record.Loops[i])).IsEqualTo(JsonSerializer.Serialize(stock.Loops[i]));
        for (var i = 0; i < stock.Edges.Length; i++)
            if (i is not (7 or 9))
                await Assert.That(JsonSerializer.Serialize(record.Edges[i])).IsEqualTo(JsonSerializer.Serialize(stock.Edges[i]));
    }

    private static BrepEdgeId PickOriginalRim(Brep body) =>
        body.ClosestEdgeTo(new Point3d(0, 24, 0)) is { Edge: { } edge, Distance: < Tolerance } ? edge :
            throw new InvalidOperationException("The independent lower circular rim must be present.");

    private static async Task CheckMaterial(Brep body, Point3d point, bool isVoid)
    {
        var classification = body.ClassifyPoint(point);
        await Assert.That(classification.Region is { } region && body.GetRegion(region).IsVoid == isVoid).IsTrue();
    }

    private static double MeridianRoundDebit()
    {
        const double slope = .25;
        const double baseRadius = 24;
        var normalScale = double.Hypot(1, slope);
        var center = baseRadius + slope * Radius - Radius * normalScale;
        var height = Radius * (1 - slope / normalScale);
        var x = height - Radius;
        var stock = baseRadius * baseRadius * height + baseRadius * slope * height * height +
            slope * slope * height * height * height / 3;
        var round = (center * center + Radius * Radius) * height - (x * x * x + Radius * Radius * Radius) / 3 +
            center * (x * Math.Sqrt(Radius * Radius - x * x) + Radius * Radius * (Math.Asin(x / Radius) + Math.PI / 2));
        return Math.PI * (stock - round);
    }

    internal static async Task<BrepRecord> ReadArchivedBrep()
    {
        const string name = "issue_19724_cone_rib_round.bodies.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", name));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("104F7AA8C8AC01415F5A874EB17EADB8F67C7CFD123ED80FB14C0483CF1CF462");
        using var zip = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        var saved = (await JsonNode.ParseAsync(zip))?["b1"] ?? throw new InvalidOperationException("The native companion must contain b1.");
        // The neighboring native short-rib regression replays this same geometry with its retained blend net.
        var faces = saved["faces"]?.AsArray() ?? throw new InvalidOperationException("The archive is missing its face shapes.");
        var blend = faces.OfType<JsonObject>().Single(face => face["surface"]?["kind"]?.GetValue<string>() == "blend");
        blend["surface"] = blend["nurbs"]?.DeepClone() ?? throw new InvalidOperationException("The original blend net is required.");
        blend.Remove("nurbs");
        using var record = JsonDocument.Parse(saved.ToJsonString());
        return BrepConverter.FromSolidCoreRecord(record.RootElement);
    }

    internal static Brep ReadStrict(BrepRecord snapshot)
    {
        var record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(snapshot)) ??
            throw new InvalidOperationException("The exact rim must read back from the JSON record.");
        BrepConverter.ValidateRecord(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(record, validateTopology: true);
    }
}
