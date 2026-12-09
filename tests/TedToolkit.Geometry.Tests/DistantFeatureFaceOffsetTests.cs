// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays gallery #745 using its held input and the offset result used by the following operation.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class DistantFeatureFaceOffsetTests
{
    private static readonly BrepFaceId SelectedEnd = new(2);
    private static readonly int[] BossEdges = [4, 5, 6, 7, 16, 17, 18, 19, 20, 21, 22, 23];
    private static readonly int[] MovedCorners = [0, 1, 9, 10];

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_extend_the_planar_end_and_retain_the_distant_freeform_boss(bool placed)
    {
        var source = ReadStock();
        var reference = ReadBody("745-offset-face-then-cut-boss-away.bodies.json.gz", "b24",
            "C4388062C61B94C740EB6E0F91CA9F753ED1F95D3815BD47DB1EA892872E9B06");
        var placement = placed ? new Transform3d(new(125, -256, 8), new(0, 1, 0), new(0, 0, 1)) : Transform3d.Identity;
        if (placed)
        {
            source = Place(source, placement);
            reference = Place(reference, placement);
        }
        var before = JsonSerializer.Serialize(source);
        var stock = await ReadFull(source);
        var expected = await ReadFull(reference);
        var canonical = BrepConverter.ToRecordWithRadialUses(stock);

        var moved = BrepOperations.OffsetFaces(source, [SelectedEnd], 1);
        var result = await ReadFull(moved);
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(result.GetVolume(1e-8)).IsEqualTo(8671.510661477052).Within(1e-4);
        await Assert.That(result.GetVolume(1e-8) - stock.GetVolume(1e-8)).IsEqualTo(200d).Within(1e-6);
        await Assert.That(result.GetSurfaceArea(1e-8)).IsEqualTo(3043.25184352357).Within(1e-4);
        await Assert.That(result.GetSurfaceArea(1e-8) - stock.GetSurfaceArea(1e-8)).IsEqualTo(60d).Within(1e-6);
        await Assert.That(result.GetFaceArea(SelectedEnd, 1e-8)).IsEqualTo(200d).Within(1e-8);
        await Assert.That(result.GetBounds(BrepBoundsMode.Tight).IsApproximatelyEqualTo(expected.GetBounds(BrepBoundsMode.Tight))).IsTrue();
        await Assert.That(moved.Tolerance).IsEqualTo(canonical.Tolerance);
        await Assert.That(JsonSerializer.Serialize(moved.Shells)).IsEqualTo(JsonSerializer.Serialize(canonical.Shells));
        await Assert.That(JsonSerializer.Serialize(moved.Regions)).IsEqualTo(JsonSerializer.Serialize(canonical.Regions));

        for (var i = 0; i < moved.Vertices.Length; i++)
        {
            var original = stock.GetVertex(new(i)).Point;
            var actual = result.GetVertex(new(i)).Point;
            var pinned = expected.GetVertex(new(i)).Point;
            var displacement = placement.Transform(new Vector3d(-1, 0, 0));
            var prescribed = MovedCorners.Contains(i)
                ? new Point3d(original.X + displacement.X, original.Y + displacement.Y, original.Z + displacement.Z) : original;
            await Assert.That(actual).IsEqualTo(prescribed);
            await Assert.That(actual).IsEqualTo(pinned);
            await Assert.That(moved.Vertices[i].Tolerance).IsEqualTo(canonical.Vertices[i].Tolerance);
        }

        foreach (var index in new[] { 0, 4, 5, 6, 7, 8, 9, 10 })
            await Assert.That(JsonSerializer.Serialize(moved.Faces[index])).IsEqualTo(JsonSerializer.Serialize(canonical.Faces[index]));
        await Assert.That(canonical.Faces[0].Loops.Length).IsEqualTo(2);
        var roofHole = canonical.Faces[0].Loops[1];
        await Assert.That(JsonSerializer.Serialize(moved.Loops[roofHole])).IsEqualTo(JsonSerializer.Serialize(canonical.Loops[roofHole]));

        foreach (var i in BossEdges)
        {
            var old = canonical.Edges[i];
            var held = moved.Edges[i];
            await Assert.That(JsonSerializer.Serialize(held)).IsEqualTo(JsonSerializer.Serialize(old));
            var references = old.Uses!.Value;
            await Assert.That(references.Length).IsEqualTo(2);
            foreach (var use in references)
            {
                var previous = canonical.Loops[canonical.Faces[use.Face].Loops[use.LoopIndex]].Trims[use.TrimIndex];
                var retained = moved.Loops[moved.Faces[use.Face].Loops[use.LoopIndex]].Trims[use.TrimIndex];
                await Assert.That(JsonSerializer.Serialize(retained)).IsEqualTo(JsonSerializer.Serialize(previous));
            }
            var nativeEdge = expected.GetEdge(new(i));
            var actualEdge = result.GetEdge(new(i));
            await Assert.That(result.GetRadialEdgeUses(new(i)).SequenceEqual(expected.GetRadialEdgeUses(new(i)))).IsTrue();
            for (var k = 0; k <= 8; k++)
            {
                var station = k / 8d;
                var point = actualEdge.Curve.Evaluate(actualEdge.Interval.Evaluate(station));
                var nativePoint = nativeEdge.Curve.Evaluate(nativeEdge.Interval.Evaluate(station));
                await Assert.That(new Vector3d(point.X - nativePoint.X, point.Y - nativePoint.Y, point.Z - nativePoint.Z).Length)
                    .IsLessThanOrEqualTo(1e-8);
            }
        }
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);
    }

    [Test]
    public async Task Should_refuse_the_planar_boss_top_when_the_adjacent_supports_are_curved()
    {
        var source = ReadStock();
        var stock = await ReadFull(source);
        var top = new BrepFaceId(7);
        var neighboringFaces = stock.GetFaceEdgeIds(top).SelectMany(edge => stock.GetRadialEdgeUses(edge).ToArray())
            .Select(use => use.Face).Where(face => face != top).Distinct().ToArray();
        await Assert.That(stock.GetFace(top).Plane is not null).IsTrue();
        await Assert.That(neighboringFaces.Count(face => stock.GetFace(face).Plane is null)).IsEqualTo(3);
        var before = JsonSerializer.Serialize(source);
        await Assert.That(() => BrepOperations.OffsetFaces(source, [top], 1)).Throws<NotSupportedException>();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);
    }

    [Test]
    public async Task Should_refuse_a_rectangular_end_whose_rails_are_oblique_to_the_move()
    {
        // Shearing the stock keeps the selected rectangle in X=0 while tilting two side supports and all four rails.
        var source = Place(ReadStock(), new(default, new(1, .125, 0), new(0, 1, 0), new(0, 0, 1)));
        var stock = await ReadFull(source);
        await Assert.That(stock.GetFaceArea(SelectedEnd, 1e-8)).IsEqualTo(200d).Within(1e-8);
        await Assert.That(stock.GetVertex(new(2)).Point.Y - stock.GetVertex(new(1)).Point.Y).IsEqualTo(5d);
        var before = JsonSerializer.Serialize(source);
        await Assert.That(() => BrepOperations.OffsetFaces(source, [SelectedEnd], 1)).Throws<NotSupportedException>();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);
    }

    private static async Task<Brep> ReadFull(BrepRecord record)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var report = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(report.IsValid).IsTrue().Because(string.Join(" | ", report.Findings));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((11, 24, 16));
        return body;
    }

    private static BrepRecord Place(BrepRecord record, Transform3d placement) =>
        BrepConverter.ToRecordWithRadialUses(BrepConverter.ToKernel(record, validateTopology: true).Transform(placement));

    private static BrepRecord ReadStock() => ReadBody("745-offset-face-on-body-with-distant-freeform-boss.bodies.json.gz", "b17",
        "171FF66DD4DB2C8442625A5AB7E84C915EAD618A0B24780665E836EE6B41D7AA");

    private static BrepRecord ReadBody(string name, string key, string hash)
    {
        using var input = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", name));
        if (System.Convert.ToHexString(SHA256.HashData(input)) != hash)
            throw new InvalidDataException($"The saved native #745 fixture '{name}' differs from the pin.");
        input.Position = 0;
        using var gzip = new GZipStream(input, CompressionMode.Decompress);
        using var document = JsonDocument.Parse(gzip);
        return BrepConverter.FromSolidCoreRecord(document.RootElement.GetProperty(key));
    }
}
