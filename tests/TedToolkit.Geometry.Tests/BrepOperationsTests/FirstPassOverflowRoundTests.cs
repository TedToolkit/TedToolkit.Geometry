// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class FirstPassOverflowRoundTests
{
    /// <summary>Verifies the full-depth #5158 wall round, clipped near bore, and unchanged distant bore through selected rounds.</summary>
    [Test]
    public async Task Should_keep_the_bores_and_clip_only_the_hole_that_crosses_the_round()
    {
        const string archive = "5158-fillet-adjacent-plate-edges-as-thick-as-plate.bodies.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", archive));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("A3EEB4F8DB15795FCB9A600E370D87853AF3F0F7DB6F3ADE8DF475FB0F5108CD");
        using var gzip = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var json = await JsonDocument.ParseAsync(gzip);
        var source = BrepConverter.FromSolidCoreRecord(json.RootElement.GetProperty("b13"));
        source.ValidateTopology(requireMatchingTrimParameters: true);
        var initial = BrepConverter.ToKernel(source, validateTopology: true);
        var normalized = BrepConverter.ToRecordWithRadialUses(initial);
        var snapshot = JsonSerializer.Serialize(source);
        var selection = Enumerable.Range(0, initial.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
            initial.ClosestPointOnEdge(id, new(-15, 0, 2)) is { Distance: <= 1e-8, EdgeParameter: { } t } &&
            initial.GetEdge(id).Interval is var clock && clock.Min < t && t < clock.Max);

        var accepted = BrepOperations.TryRoundSelectedEdges(source, [new(selection, 2)], out var output, out var made);

        await Assert.That(accepted).IsTrue();
        await Assert.That(made.Length).IsEqualTo(1);
        var portable = output!;
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((8, 21, 14));
        // Independent quarter-round strip volume with the original empty bore crescent restored.
        await Assert.That(result.GetVolume(1e-9)).IsEqualTo(1706.889016021588).Within(2e-7);

        var near = new BrepFaceId(6);
        var distant = new BrepFaceId(7);
        var joint = result.GetFaceEdgeIds(made[0]).Intersect(result.GetFaceEdgeIds(near)).Single();
        await Assert.That(result.TryBoundEdgeTrimGap(joint, 8e-7, out _)).IsTrue();
        var rail = result.GetEdge(joint);
        var endpoints = new[] { result.GetVertex(rail.StartVertex!.Value).Point, result.GetVertex(rail.EndVertex!.Value).Point }
            .OrderBy(point => point.Y).ToArray();
        var dy = Math.Sqrt(3.175 * 3.175 - 2.2 * 2.2);
        await Assert.That(endpoints[0].OffsetFrom(new(-13, 8.2 - dy, 2)).Length).IsLessThan(1e-8);
        await Assert.That(endpoints[1].OffsetFrom(new(-13, 8.2 + dy, 2)).Length).IsLessThan(1e-8);

        await Assert.That(JsonSerializer.Serialize(portable.Faces[distant.Index].Surface))
            .IsEqualTo(JsonSerializer.Serialize(normalized.Faces[distant.Index].Surface));
        var oldDistant = initial.GetFaceEdgeIds(distant).OrderBy(id => id.Index).ToArray();
        var newDistant = result.GetFaceEdgeIds(distant).OrderBy(id => id.Index).ToArray();
        await Assert.That(newDistant.SequenceEqual(oldDistant)).IsTrue();
        foreach (var id in oldDistant)
        {
            var before = initial.GetEdge(id);
            var after = result.GetEdge(id);
            await Assert.That(after.Interval).IsEqualTo(before.Interval);
            await Assert.That(after.Curve.Evaluate(after.Interval.Midpoint).OffsetFrom(before.Curve.Evaluate(before.Interval.Midpoint)).Length)
                .IsLessThan(1e-10);
        }
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);
    }
}
