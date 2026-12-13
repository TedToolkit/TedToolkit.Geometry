// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NotchedBoxOutlineRoundTests
{
    /// <summary>Verifies the four R8 rounds join around the notch and preserve the analytic enclosed material.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_join_all_four_rounds_and_trim_the_near_corner_at_the_notch(bool native)
    {
        var input = await ReadStock(native);
        input.ValidateTopology(requireMatchingTrimParameters: true);
        var stock = BrepConverter.ToKernel(input, validateTopology: true);
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(stock.GetVolume(1e-9)).IsEqualTo(11925).Within(1e-8);
        var snapshot = JsonSerializer.Serialize(input);
        var rounds = SelectOutlineRounds(stock, reverse: !native);

        var accepted = BrepOperations.TryRoundSelectedEdges(input, rounds, out var output, out var made);

        await Assert.That(accepted).IsTrue();
        await Assert.That(made.Length).IsEqualTo(4);
        await Assert.That(made.Distinct().OrderBy(id => id.Index).SequenceEqual(made)).IsTrue();
        var portable = output!;
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((13, 30, 19));
        await Assert.That(result.GetVolume(1e-9)).IsEqualTo(10198.718038816).Within(1.019872e-6);

        var front = made.Single(id => result.GetFace(id).SurfaceLabel is CylinderFaceLabel label &&
            Math.Abs(label.Frame.ZAxis.X) > .999999 && Math.Abs(label.Frame.Origin.Y - 8) < 1e-8);
        var right = made.Single(id => result.GetFace(id).SurfaceLabel is CylinderFaceLabel label &&
            Math.Abs(label.Frame.ZAxis.Y) > .999999 && Math.Abs(label.Frame.Origin.X - 32) < 1e-8);
        var mitre = result.GetFaceEdgeIds(front).Intersect(result.GetFaceEdgeIds(right)).Single();
        var edge = result.GetEdge(mitre);
        var ends = new[] { result.GetVertex(edge.StartVertex!.Value).Point, result.GetVertex(edge.EndVertex!.Value).Point }
            .OrderBy(point => point.Z).ToArray();
        var strip = 1 / (8 + Math.Sqrt(63));
        await Assert.That(ends[0].OffsetFrom(new(40 - strip, strip, 3)).Length).IsLessThan(1e-7);
        await Assert.That(ends[1].OffsetFrom(new(32, 8, 10)).Length).IsLessThan(1e-7);
        await Assert.That(result.TryBoundEdgeTrimGap(mitre, 2e-6, out _)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    /// <summary>Preserves a valid sharp stock with an explicitly authored bottom-face tolerance.</summary>
    [Test]
    public async Task Should_refuse_when_the_unrounded_bottom_face_has_an_authored_tolerance()
    {
        const double faceTolerance = 1e-6;
        var input = await ReadStock(native: false);
        var stock = BrepConverter.ToKernel(input, validateTopology: true);
        var bottom = Enumerable.Range(0, stock.Faces.Length).Select(i => new BrepFaceId(i)).Single(id =>
            stock.GetFaceEdgeIds(id).All(edgeId => stock.GetEdge(edgeId) is { StartVertex: { } start, EndVertex: { } end } &&
                Math.Abs(stock.GetVertex(start).Point.Z) < 1e-8 && Math.Abs(stock.GetVertex(end).Point.Z) < 1e-8));
        var annotated = input with
        {
            Faces = input.Faces.SetItem(bottom.Index, input.Faces[bottom.Index] with { Tolerance = faceTolerance }),
        };
        annotated.ValidateTopology(requireMatchingTrimParameters: true);
        var annotatedStock = BrepConverter.ToKernel(annotated, validateTopology: true);
        await Assert.That(annotatedStock.GetFace(bottom).Tolerance).IsEqualTo(faceTolerance);
        await Assert.That(annotatedStock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var snapshot = JsonSerializer.Serialize(annotated);
        var rounds = SelectOutlineRounds(annotatedStock, reverse: false);

        var accepted = BrepOperations.TryRoundSelectedEdges(annotated, rounds, out var output, out var made);

        await Assert.That(accepted).IsFalse();
        await Assert.That(output).IsNull();
        await Assert.That(made.IsEmpty).IsTrue();
        annotated.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(JsonSerializer.Serialize(annotated)).IsEqualTo(snapshot);
    }

    private static BrepEdgeRound[] SelectOutlineRounds(Brep stock, bool reverse)
    {
        Point3d[] picks = [new(20, 0, 10), new(40, 15, 10), new(20, 30, 10), new(0, 15, 10)];
        var ordered = reverse ? Enumerable.Reverse(picks) : picks;
        return ordered.Select(point => new BrepEdgeRound(Pick(point), 8)).ToArray();

        BrepEdgeId Pick(Point3d point) => Enumerable.Range(0, stock.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
            stock.ClosestPointOnEdge(id, point) is { Distance: <= 1e-8, EdgeParameter: { } t } &&
            stock.GetEdge(id).Interval is var range && range.Min < t && t < range.Max);
    }

    private static async Task<BrepRecord> ReadStock(bool native)
    {
        var (name, hash) = native
            ? ("issue_2364_solidcraft_1080_notched_block.smb", "CD69B91C2F8799F8E9BA5006BF9129C03B52E0285DCD4A0C5FD9447F07DDA7CE")
            : ("1080-fillet-notched-block-top-outline-r8.bodies.json.gz", "1FFDC5066EE16AA7CD55A108B7D0CEEFEDF0657284E2F6605D20B1CD968E364B");
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", name));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes))).IsEqualTo(hash);
        if (native)
            return BrepConverter.ToRecordWithRadialUses(LegacyBrepFileReader.Read(bytes, LegacyDatabaseEncoding.BinaryLittleEndian));
        using var gzip = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var json = await JsonDocument.ParseAsync(gzip);
        return BrepConverter.FromSolidCoreRecord(json.RootElement.GetProperty("b12"));
    }
}
