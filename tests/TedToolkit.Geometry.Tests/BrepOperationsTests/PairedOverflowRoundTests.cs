// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class PairedOverflowRoundTests
{
    /// <summary>Verifies that the #5158 second round joins the first across the actual equal-cylinder mitre.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_join_the_overflow_pass_to_the_adjacent_round(bool reverse)
    {
        const string archive = "5158-fillet-adjacent-plate-edges-as-thick-as-plate.bodies.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", archive));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("A3EEB4F8DB15795FCB9A600E370D87853AF3F0F7DB6F3ADE8DF475FB0F5108CD");
        using var gzip = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var json = await JsonDocument.ParseAsync(gzip);
        var input = BrepConverter.FromSolidCoreRecord(json.RootElement.GetProperty("b13"));
        input.ValidateTopology(requireMatchingTrimParameters: true);
        var stock = BrepConverter.ToKernel(input, validateTopology: true);
        var snapshot = JsonSerializer.Serialize(input);
        var overflow = new BrepEdgeRound(Pick(new(-15, 0, 2)), 2);
        var adjacent = new BrepEdgeRound(Pick(new(0, 15.5, 2)), 2);
        var rounds = reverse ? new[] { adjacent, overflow } : new[] { overflow, adjacent };

        var accepted = BrepOperations.TryRoundSelectedEdges(input, rounds, out var output, out var made);

        await Assert.That(accepted).IsTrue();
        await Assert.That(made.Length).IsEqualTo(2);
        await Assert.That(made[0].Index < made[1].Index).IsTrue();
        var portable = output!;
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((8, 21, 14));
        await Assert.That(result.GetVolume(1e-9)).IsEqualTo(1681.903758348).Within(1.681904e-7);

        var overflowFace = made.Single(id => IsRoundAlong(id, new(0, 1, 0)));
        var adjacentFace = made.Single(id => IsRoundAlong(id, new(1, 0, 0)));
        var joint = result.GetFaceEdgeIds(overflowFace).Intersect(result.GetFaceEdgeIds(adjacentFace)).Single();
        var edge = result.GetEdge(joint);
        await Assert.That(result.TryBoundEdgeTrimGap(joint, 2e-8, out _)).IsTrue();
        var ends = new[] { result.GetVertex(edge.StartVertex!.Value).Point, result.GetVertex(edge.EndVertex!.Value).Point }
            .OrderBy(point => point.Z).ToArray();
        await Assert.That(ends[0].OffsetFrom(new(-15, 15.5, 0)).Length).IsLessThan(1e-8);
        await Assert.That(ends[1].OffsetFrom(new(-13, 13.5, 2)).Length).IsLessThan(1e-8);
        var middle = edge.Curve.Evaluate(edge.Interval.Midpoint);
        await Assert.That(middle.X + middle.Y).IsEqualTo(.5).Within(1e-8);
        await Assert.That(double.Hypot(middle.X + 13, middle.Z)).IsEqualTo(2).Within(1e-8);
        await Assert.That(double.Hypot(middle.Y - 13.5, middle.Z)).IsEqualTo(2).Within(1e-8);
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);

        BrepEdgeId Pick(Point3d point) => Enumerable.Range(0, stock.Edges.Length).Select(index => new BrepEdgeId(index)).Single(id =>
            stock.ClosestPointOnEdge(id, point) is { Distance: <= 1e-8, EdgeParameter: { } t } &&
            stock.GetEdge(id).Interval is var clock && clock.Min < t && t < clock.Max);

        bool IsRoundAlong(BrepFaceId id, Vector3d direction) => result.GetFace(id).SurfaceLabel is CylinderFaceLabel cylinder &&
            Math.Abs(cylinder.Radius - 2) <= 1e-8 && cylinder.Frame.ZAxis.Cross(direction).Length <= 1e-8;
    }
}
