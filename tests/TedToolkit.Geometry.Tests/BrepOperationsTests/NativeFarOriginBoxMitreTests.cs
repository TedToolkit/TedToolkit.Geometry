// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the rectangular placements of SolidCore #22467 in solidcore-ops/tests/blend.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeFarOriginBoxMitreTests
{
    private const double Radius = 4;
    private const double Tolerance = 1e-8;

    [Test]
    [Arguments(2, 8, 17, 11, 1, 0)]
    [Arguments(11, 23, 43, 22, 2, 6)]
    [Arguments(12, 26, 48, 24, 0, 8)]
    public async Task Should_keep_box_mitre_contacts_exact_after_translation(
        int count, int faces, int edges, int vertices, int mitres, int balls)
    {
        var origin = await CheckPlacement(0, count, faces, edges, vertices, mitres, balls);
        var placed = await CheckPlacement(2000, count, faces, edges, vertices, mitres, balls);
        await Assert.That(placed.Volume).IsEqualTo(origin.Volume).Within(1e-5);
        await Assert.That(placed.Zone).IsLessThanOrEqualTo(2 * origin.Zone + 1e-6);

        if (count == 12)
        {
            const double x = 52, y = 32, z = 12;
            var steiner = x * y * z + 2 * Radius * (x * y + y * z + z * x) +
                Math.PI * Radius * Radius * (x + y + z) + 4d / 3 * Math.PI * Radius * Radius * Radius;
            await Assert.That(origin.Volume).IsEqualTo(steiner).Within(1e-4);
            await Assert.That(placed.Volume).IsEqualTo(steiner).Within(1e-4);
        }
    }

    [Test]
    [Arguments(2)]
    [Arguments(11)]
    public async Task Should_refuse_a_subresolution_mitred_box_without_changing_the_record(int count)
    {
        const double zone = 1e-5;
        var input = BrepConverter.ToRecordWithRadialUses(MakeBox(2000)) with { Tolerance = zone };
        var stock = ReadStrict(input);
        var request = Array.ConvertAll(PickEdges(stock, 2000, count), edge => new BrepEdgeRound(edge, 4e-5));
        var before = JsonSerializer.Serialize(input);
        await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(input, request, out var result, out var faces,
            out var refusal)).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(faces.IsEmpty).IsTrue();
        var details = refusal is BrepSelectedRoundRefusal.RoundTooSmall tooSmall ? tooSmall.Details :
            throw new InvalidOperationException("The selected radius must receive the existing resolution refusal.");
        await Assert.That(details.Edge).IsEqualTo(request[0].Edge);
        await Assert.That(details.Tolerance).IsEqualTo(zone);
        await Assert.That(details.SmallestRadius).IsEqualTo(8 * zone / Math.Sqrt(2) * (1 + 1e-6)).Within(1e-14);
        await Assert.That(BrepOperations.TryRoundSelectedEdges(input, request, out var legacy, out var legacyFaces,
            out var legacyRefusal)).IsFalse();
        await Assert.That(legacy).IsNull();
        await Assert.That(legacyFaces.IsEmpty).IsTrue();
        await Assert.That(legacyRefusal).IsEqualTo((BrepRoundTooSmallRefusal?)details);
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
    }

    [Test]
    public async Task Should_refuse_unequal_radii_at_a_shared_box_corner()
    {
        var source = MakeBox(2000);
        var input = BrepConverter.ToRecordWithRadialUses(source);
        var before = JsonSerializer.Serialize(input);
        var edges = PickEdges(source, 2000, 2);
        BrepEdgeRound[] requests = [new(edges[0], 4), new(edges[1], 3)];
        await Assert.That(ExactRoundBuilder.TryRoundEdges(source, requests, out var kernel)).IsFalse();
        await Assert.That(kernel).IsNull();
        await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(input, requests, out var result, out var faces,
            out var refusal)).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(faces.IsEmpty).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(before);
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
    }

    private static async Task<(double Volume, double Zone)> CheckPlacement(double x, int count, int faces, int edges, int vertices,
        int mitres, int balls)
    {
        var input = Exchange(BrepConverter.ToRecordWithRadialUses(MakeBox(x)));
        var source = ReadStrict(input);
        var before = JsonSerializer.Serialize(input);
        var picked = PickEdges(source, x, count);
        await Assert.That(picked.Distinct().Count()).IsEqualTo(count);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(source.GetVolume(1e-9)).IsEqualTo(48000d).Within(1e-5);
        var forward = await RunSelection(picked);
        if (mitres > 0)
        {
            Array.Reverse(picked);
            var reverse = await RunSelection(picked);
            await Assert.That(reverse.Kernel).IsEqualTo(forward.Kernel);
            await Assert.That(reverse.Portable).IsEqualTo(forward.Portable);
        }
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(before);
        return (forward.Volume, forward.Zone);

        async Task<(string Kernel, string Portable, double Volume, double Zone)> RunSelection(BrepEdgeId[] selected)
        {
            await Assert.That(ExactRoundBuilder.TryRoundEdges(source, selected, Radius, out var kernel, Tolerance)).IsTrue();
            var rounds = Array.ConvertAll(selected, edge => new BrepEdgeRound(edge, Radius));
            await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(input, rounds, out var portable, out var roundFaces,
                out var refusal)).IsTrue();
            await Assert.That(refusal).IsNull();
            if (kernel is null || portable is null)
                throw new InvalidOperationException("Both ordinary entries must round the selected box edges.");
            var kernelRecord = Exchange(BrepConverter.ToRecordWithRadialUses(kernel));
            var portableRecord = Exchange(portable);
            var core = ReadStrict(kernelRecord);
            var result = ReadStrict(portableRecord);
            var volume = await CheckResult(result, count, faces, edges, vertices, mitres, balls);
            var coreVolume = await CheckResult(core, count, faces, edges, vertices, mitres, balls);
            await Assert.That(coreVolume).IsEqualTo(volume).Within(1e-5);
            var namedFaces = Enumerable.Range(0, result.Faces.Length).Where(index =>
                result.GetFace(new(index)).SurfaceLabel is CylinderFaceLabel or BallPatchLabel);
            await Assert.That(roundFaces.Select(face => face.Index).SequenceEqual(namedFaces)).IsTrue();
            var zone = Math.Max(core.Edges.ToArray().Max(edge => edge.Tolerance), result.Edges.ToArray().Max(edge => edge.Tolerance));
            return (JsonSerializer.Serialize(kernelRecord), JsonSerializer.Serialize(portableRecord), volume, zone);
        }
    }

    private static async Task<double> CheckResult(Brep body, int count, int faces, int edges, int vertices, int mitres, int balls)
    {
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((faces, edges, vertices));
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        var patches = body.Faces.ToArray();
        await Assert.That(patches.Count(face => face.SurfaceLabel is CylinderFaceLabel { Radius: Radius })).IsEqualTo(count);
        await Assert.That(patches.Count(face => face.SurfaceLabel is BallPatchLabel)).IsEqualTo(balls);
        await Assert.That(patches.Any(face => face.SurfaceLabel is TorusFaceLabel)).IsFalse();

        var shared = 0;
        for (var index = 0; index < body.Edges.Length; index++)
        {
            var id = new BrepEdgeId(index);
            var radial = body.GetRadialEdgeUses(id).ToArray();
            if (radial is not [var first, var second] || first.Face == second.Face ||
                body.GetFace(first.Face).SurfaceLabel is not CylinderFaceLabel ||
                body.GetFace(second.Face).SurfaceLabel is not CylinderFaceLabel)
                continue;
            shared++;
            if (body.GetEdge(id) is not { Curve: BSplineCurve ellipse, StartVertex: { } start, EndVertex: { } end } edge)
                throw new InvalidOperationException("The mitre is a spatial ellipse shared by its two round faces.");
            await Assert.That(ellipse.Degree).IsEqualTo(2);
            await Assert.That(ellipse.ControlPoints.Length).IsEqualTo(3);
            await Assert.That(ellipse.Weights[1]).IsEqualTo(Math.Sqrt(.5));
            await Assert.That(ellipse.Evaluate(edge.Interval.Min)).IsEqualTo(body.GetVertex(start).Point);
            await Assert.That(ellipse.Evaluate(edge.Interval.Max)).IsEqualTo(body.GetVertex(end).Point);
            await Assert.That(body.TryBoundEdgeTrimGap(id, Tolerance, out var gap)).IsTrue();
            await Assert.That(gap).IsLessThanOrEqualTo(Tolerance);
        }
        await Assert.That(shared).IsEqualTo(mitres);
        return body.GetVolume(1e-9);
    }

    private static Brep MakeBox(double x) => BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(x, 0, 0)), 60, 40, 20);

    private static BrepEdgeId[] PickEdges(Brep body, double x, int count)
    {
        if (count == 12)
            return Enumerable.Range(0, 12).Select(index => new BrepEdgeId(index)).ToArray();
        if (count == 2)
            return [Pick(new(x + 30, 0, 20)), Pick(new(x + 60, 20, 20))];
        Point3d[] stations =
        [
            new(x + 30, 0, 20), new(x + 60, 20, 20), new(x + 30, 40, 20), new(x, 20, 20),
            new(x + 30, 0, 0), new(x + 60, 20, 0), new(x + 30, 40, 0), new(x, 20, 0),
            new(x + 60, 0, 10), new(x + 60, 40, 10), new(x, 40, 10),
        ];
        return stations.Select(Pick).OrderBy(edge => edge.Index).ToArray();

        BrepEdgeId Pick(Point3d point)
        {
            var hit = body.ClosestEdgeTo(point);
            if (hit is not { Distance: 0, Edge: { } edge })
                throw new InvalidOperationException("Each native station must pick its actual box edge midpoint.");
            return edge;
        }
    }

    private static BrepRecord Exchange(BrepRecord record) =>
        JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record)) ??
        throw new InvalidOperationException("The box must survive geometry record exchange.");

    private static Brep ReadStrict(BrepRecord record)
    {
        BrepConverter.ValidateRecord(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(record, validateTopology: true);
    }
}
