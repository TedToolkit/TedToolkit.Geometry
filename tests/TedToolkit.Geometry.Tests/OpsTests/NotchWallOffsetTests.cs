// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore/tests/kernel_cases/shell/26099-offset-face-wall-in-*.json.

using System.IO.Compression;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class NotchWallOffsetTests
{
    private const string JustPast = "26099-offset-face-wall-in-just-past-a-notch";
    private const string Past = "26099-offset-face-wall-in-past-a-notch";

    [Test]
    [Arguments(JustPast, -.08)]
    [Arguments(Past, -.5)]
    public async Task Should_close_both_notches_and_keep_the_plug(string name, double distance,
        CancellationToken cancellationToken)
    {
        using var entry = JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", name + ".json")));
        var data = entry.RootElement;
        var operation = data.GetProperty("calls").EnumerateArray().Single(call => call.GetProperty("op").GetString() == "offset_faces");
        var parameters = operation.GetProperty("params");
        var picked = parameters.GetProperty("faces").GetProperty("picked").EnumerateArray().Single();
        await Assert.That(picked.GetProperty("index").GetInt32()).IsEqualTo(0);
        await Assert.That(parameters.GetProperty("distance").GetDouble()).IsEqualTo(distance);
        await Assert.That(data.GetProperty("records").GetString()).IsEqualTo(name + ".bodies.json.gz");

        // The native copy and operand-0 tag leave b17's entity numbering intact.
        var source = ReadSource(name);
        var before = JsonSerializer.Serialize(source);
        var result = BrepOperations.OffsetFacesWithHistory(source, [new(0)], distance, cancellationToken: cancellationToken);
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);
        var body = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(result.Body))!;
        body.ValidateTopology(requireMatchingTrimParameters: true);
        var check = BrepOperations.Check(body, BrepValidationLevel.Full, cancellationToken: cancellationToken);
        await Assert.That(check.IsValid).IsTrue();
        var solid = BrepConverter.ToKernel(body, validateTopology: true);
        await Assert.That(solid.IsManifoldSolid).IsTrue();
        await Assert.That(solid.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward).IsTrue();

        // The rig also measures a simplified body. The immediate operation keeps both periodic seams.
        var counts = data.GetProperty("outcome").GetProperty("raw_counts");
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((
            counts.GetProperty("faces").GetInt32(), counts.GetProperty("edges").GetInt32(), counts.GetProperty("vertices").GetInt32()));
        var expected = data.GetProperty("expected");
        var volume = expected.GetProperty("volume_mm3").GetDouble();
        var area = data.GetProperty("rig").GetProperty("measured").GetProperty("area_mm2").GetDouble();
        var relative = expected.GetProperty("tolerance").GetProperty("rel").GetDouble();
        var measured = BrepOperations.Measure(body, 1e-10);
        await Assert.That((measured.SolidCount, measured.VoidCount)).IsEqualTo((expected.GetProperty("body_count").GetInt32(), 0));
        await Assert.That(measured.Volume).IsEqualTo(volume).Within(relative * volume);
        await Assert.That(measured.SurfaceArea).IsEqualTo(area).Within(relative * area);
        await CheckHistory(source, body, result.History, 20 + distance);
    }

    private static async Task CheckHistory(BrepRecord source, BrepRecord body, BrepHistory history, double radius)
    {
        history.ValidateCounts(new(body.Faces.Length, body.Edges.Length), [new(source.Faces.Length, source.Edges.Length)]);
        var originals = history.Faces.Select(face => face.Origins.Single().Index).ToArray();
        await Assert.That(originals.Order().SequenceEqual([0, 1, 2, 7, 8, 9])).IsTrue();
        for (var i = 0; i < originals.Length; i++)
        {
            await Assert.That(history.Faces[i].Origins.Single()).IsEqualTo(BrepHistoryFaceOrigin.Face(0, originals[i]));
            await Assert.That(history.Faces[i].Change).IsEqualTo(originals[i] == 0 ? BrepHistoryChange.Modified : BrepHistoryChange.Kept);
        }

        // b17's pocket walls 3 and 6 used to meet plug halves 8 and 9. Once the pocket is
        // gone, each plug half meets wall 0 directly along a new vertical intersection.
        var y = (radius * radius + 19.4 * 19.4 - 3.04 * 3.04) / (2 * 19.4);
        var halfWidth = Math.Sqrt(radius * radius - y * y);
        var intersections = new List<int>();
        var retained = new List<int>();
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var edge = body.Edges[i];
            var item = history.Edges[i];
            var faces = edge.Uses!.Value.Select(use => use.Face).Distinct().Order().ToArray();
            await Assert.That(item.Faces.SequenceEqual(faces)).IsTrue();
            var sides = faces.Select(face => originals[face]).Order().ToArray();
            if (sides is [0, 8 or 9])
            {
                await Assert.That(item.Origins.IsEmpty).IsTrue();
                intersections.Add(sides[1]);
                var start = body.Vertices[edge.StartVertex!.Value].Point;
                var end = body.Vertices[edge.EndVertex!.Value].Point;
                var x = sides[1] == 8 ? -halfWidth : halfWidth;
                foreach (var point in new[] { start, end })
                {
                    await Assert.That(point.X).IsEqualTo(x).Within(1e-8);
                    await Assert.That(point.Y).IsEqualTo(y).Within(1e-8);
                }
                await Assert.That(Math.Min(start.Z, end.Z)).IsEqualTo(2.9).Within(1e-8);
                await Assert.That(Math.Max(start.Z, end.Z)).IsEqualTo(11.3).Within(1e-8);
                continue;
            }

            var original = (BrepHistoryEdgeOrigin.Edge)item.Origins.Single();
            retained.Add(original.EdgeIndex);
            var adjacent = source.Edges[original.EdgeIndex].Uses!.Value.Select(use => use.Face).Distinct().Order();
            await Assert.That(sides.SequenceEqual(adjacent)).IsTrue();
            if (sides is [0, 2])
            {
                // Both arcs meet the same positive-X seam. Pick the plug end by its Y coordinate.
                var endpoints = new[] { body.Vertices[edge.StartVertex!.Value].Point, body.Vertices[edge.EndVertex!.Value].Point };
                var corner = endpoints.Single(point => Math.Abs(point.Y - y) <= 1e-8);
                await Assert.That(corner.Z).IsEqualTo(2.9).Within(1e-8);
                await Assert.That(corner.X).IsEqualTo(original.EdgeIndex == 2 ? -halfWidth : halfWidth).Within(1e-8);
            }
        }
        await Assert.That(intersections.Order().SequenceEqual([8, 9])).IsTrue();
        await Assert.That(retained.Order().SequenceEqual([2, 3, 4, 5, 8, 10, 11, 19, 20, 21])).IsTrue();
    }

    // An independent geometric check just past both closures. There is no native row at this distance.
    [Test]
    public async Task Should_expose_the_plug_as_soon_as_both_corners_close(CancellationToken cancellationToken)
    {
        var body = BrepOperations.OffsetFaces(ReadSource(JustPast), [new(0)], -.07, cancellationToken: cancellationToken);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((6, 12, 8));
        var solid = BrepConverter.ToKernel(body, validateTopology: true);
        await Assert.That(solid.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid).IsTrue();
        await Assert.That(solid.IsManifoldSolid).IsTrue();
        await Assert.That(solid.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward).IsTrue();

        // The exposed part of the plug is its disk less the two-circle lens.
        // Its outside arc replaces the covered wall arc for the lower 8.4 mm.
        const double wall = 20 - .07, plug = 3.04, separation = 19.4;
        var y = (wall * wall + separation * separation - plug * plug) / (2 * separation);
        var x = Math.Sqrt(wall * wall - y * y);
        var covered = Math.Acos(y / wall);
        var exposed = Math.PI - Math.Acos((separation - y) / plug);
        var extra = plug * plug * exposed - wall * wall * covered + separation * x;
        var volume = Math.PI * wall * wall * 11.2 + extra * 8.4;
        var area = 2 * (Math.PI * wall * (wall + 11.2) + extra + 8.4 * (plug * exposed - wall * covered));
        var measured = BrepOperations.Measure(body, 1e-10);
        await Assert.That(measured.Volume).IsEqualTo(volume).Within(1e-9 * volume);
        await Assert.That(measured.SurfaceArea).IsEqualTo(area).Within(1e-9 * area);
    }

    [Test]
    public async Task Should_refuse_an_open_notch_and_honor_cancellation()
    {
        var source = ReadSource(JustPast);
        var before = JsonSerializer.Serialize(source);
        // The pocket corners survive until the wall has moved inward by about 0.0690793 mm.
        await Assert.That(() => BrepOperations.OffsetFacesWithHistory(source, [new(0)], -.03)).Throws<NotSupportedException>();
        await Assert.That(() => BrepOperations.OffsetFacesWithHistory(source, [new(0)], -.08, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);
    }

    private static BrepRecord ReadSource(string name)
    {
        using var file = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", name + ".bodies.json.gz"));
        using var archive = new GZipStream(file, CompressionMode.Decompress);
        using var document = JsonDocument.Parse(archive);
        return BrepConverter.FromSolidCoreRecord(document.RootElement.GetProperty("b17"));
    }
}
