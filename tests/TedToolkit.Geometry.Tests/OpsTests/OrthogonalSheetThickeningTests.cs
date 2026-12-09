// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class OrthogonalSheetThickeningTests
{
    private const double Reach = 1e-7;

    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_thicken_both_rectangles_into_their_inside_corner(bool reversed, bool placed)
    {
        var native = await ReadStock(reversed);
        var stock = BrepConverter.ToKernel(native, validateTopology: true);
        var frame = Frame3d.Identity;
        if (placed)
        {
            var placement = Frame3d.TryCreate(new(40, 20, 10), new(0, 1, 0), new(0, 0, 1), out frame);
            await Assert.That(placement).IsTrue();
            stock = stock.Transform(Transform3d.FromFrame(frame));
        }
        var source = placed ? BrepConverter.ToRecordWithRadialUses(stock) : native;
        var fingerprint = JsonSerializer.Serialize(source);
        var normalized = BrepConverter.ToRecordWithRadialUses(stock);
        var sides = stock.Shells[0].Faces.ToArray();
        var normalizedSides = BrepConverter.ToKernel(normalized, validateTopology: true).Shells[0].Faces.ToArray();
        await Assert.That(sides.Length).IsEqualTo(4);
        await Assert.That(sides.SequenceEqual(normalizedSides)).IsTrue();
        await Assert.That(sides.First(use => use.Face.Index == 0).IsReversed).IsEqualTo(!reversed);
        await Assert.That(sides.First(use => use.Face.Index == 1).IsReversed).IsEqualTo(!reversed);
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(stock.IsManifoldSolid).IsFalse();
        await Assert.That((stock.Faces.Length, stock.Edges.Length, stock.Vertices.Length)).IsEqualTo((2, 7, 6));

        var inside = reversed ? 2d : -2d;
        var portable = BrepOperations.ThickenSheet(source, inside, symmetric: false);
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).Findings.ToArray()).IsEmpty();
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((8, 18, 12));
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(2192).Within(Reach);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo((60 + 40 - 4) * 20).Within(Reach);
        await Assert.That(Contains(body, frame.ToWorld(new Point3d(29, 1, 7)), exterior: false)).IsTrue();
        await Assert.That(Contains(body, frame.ToWorld(new Point3d(10, 1, 7)), exterior: false)).IsTrue();
        await Assert.That(Contains(body, frame.ToWorld(new Point3d(29, 10, 7)), exterior: false)).IsTrue();
        await Assert.That(Contains(body, frame.ToWorld(new Point3d(10, 10, 7)), exterior: true)).IsTrue();
        await Assert.That(Contains(body, frame.ToWorld(new Point3d(31, 1, 7)), exterior: true)).IsTrue();
        await Assert.That(body.Tolerance).IsEqualTo(stock.Tolerance);

        var originalFaces = new BrepFaceId[stock.Faces.Length];
        for (var i = 0; i < originalFaces.Length; i++)
        {
            var original = normalized.Faces[i];
            var plane = JsonSerializer.Serialize(original.Plane);
            var matches = Enumerable.Range(0, portable.Faces.Length).Where(id => JsonSerializer.Serialize(portable.Faces[id].Plane) == plane).ToArray();
            await Assert.That(matches.Length).IsEqualTo(1);
            originalFaces[i] = new(matches[0]);
            var rebuilt = portable.Faces[matches[0]];
            await Assert.That(rebuilt.ModeledDomain).IsEqualTo(original.ModeledDomain);
            await Assert.That(rebuilt.Tolerance).IsEqualTo(original.Tolerance);
        }
        foreach (var vertex in stock.Vertices.ToArray())
        {
            var located = body.Vertices.ToArray().Single(candidate => candidate.Point.OffsetFrom(vertex.Point).Length <= Reach);
            await Assert.That(located).IsEqualTo(vertex);
        }
        for (var i = 0; i < stock.Edges.Length; i++)
        {
            BrepEdgeId originalId = new(i);
            var original = stock.GetEdge(originalId);
            var p = stock.GetVertex(original.StartVertex!.Value).Point;
            var q = stock.GetVertex(original.EndVertex!.Value).Point;
            var id = Enumerable.Range(0, body.Edges.Length).Select(index => new BrepEdgeId(index)).Single(candidate =>
            {
                var edge = body.GetEdge(candidate);
                return edge.StartVertex is { } a && edge.EndVertex is { } b &&
                    body.GetVertex(a).Point.OffsetFrom(p).Length <= Reach && body.GetVertex(b).Point.OffsetFrom(q).Length <= Reach;
            });
            await Assert.That(body.GetEdge(id).Interval).IsEqualTo(original.Interval);
            await Assert.That(body.GetEdge(id).Tolerance).IsEqualTo(original.Tolerance);
            await Assert.That(JsonSerializer.Serialize(portable.Edges[id.Index].Curve))
                .IsEqualTo(JsonSerializer.Serialize(normalized.Edges[i].Curve));
            await Assert.That(body.TryBoundEdgeTrimGap(id, Reach, out _)).IsTrue();
            await Assert.That(HasOriginalUses(stock, body, originalId, id, originalFaces)).IsTrue();
        }
        await Assert.That(() => BrepOperations.ThickenSheet(source, -inside, symmetric: false)).Throws<ArgumentException>();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(fingerprint);
    }

    [Test]
    [Arguments(false, -21.0, false)]
    [Arguments(false, -2.0, true)]
    [Arguments(true, 21.0, false)]
    [Arguments(true, 2.0, true)]
    public async Task Should_refuse_an_unproved_two_face_thickening(bool reversed, double thickness, bool symmetric)
    {
        var source = await ReadStock(reversed);
        var fingerprint = JsonSerializer.Serialize(source);
        await Assert.That(() => BrepOperations.ThickenSheet(source, thickness, symmetric)).Throws<ArgumentException>();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(fingerprint);
    }

    private static bool HasOriginalUses(Brep source, Brep moved, BrepEdgeId from, BrepEdgeId to, BrepFaceId[] faces)
    {
        var preserved = source.GetRadialEdgeUses(from);
        var now = moved.GetRadialEdgeUses(to).ToArray();
        if (now.Length != 2)
            return false;
        foreach (var old in preserved)
        {
            if (now.Where(use => use.Face == faces[old.Face.Index]).ToArray() is not [var current])
                return false;
            var a = source.GetLoop(source.GetFace(old.Face).Loops[old.LoopIndex]).GetTrim(old.TrimIndex);
            var b = moved.GetLoop(moved.GetFace(current.Face).Loops[current.LoopIndex]).GetTrim(current.TrimIndex);
            if (a.IsReversed != b.IsReversed || a.ParameterCurve.DomainStart != b.ParameterCurve.DomainStart ||
                a.ParameterCurve.DomainEnd != b.ParameterCurve.DomainEnd)
                return false;
            foreach (var t in new[] { 0d, .23, .77, 1 })
                if (a.ParameterCurve.Evaluate(t) != b.ParameterCurve.Evaluate(t))
                    return false;
        }
        return true;
    }

    private static bool Contains(Brep body, Point3d p, bool exterior) =>
        body.ClassifyPoint(p, includeBoundary: false).Region is { } id &&
        body.GetRegion(id).IsExterior == exterior && (exterior || !body.GetRegion(id).IsVoid);

    private static async Task<BrepRecord> ReadStock(bool reversed)
    {
        var file = reversed ? "cov-reverse-normal-l-sheet-swaps-the-thicken-side.bodies.json.gz" :
            "5326-thicken-l-sheet-into-its-inside-corner.bodies.json.gz";
        var expected = reversed ? "7A188ACE023E3876477DCA4F36C4EBA38BEC30441DD8CC99FE513AFCD45A3E0B" :
            "E658F54F34C43D1E28B9150CB1A24618F3981A460CD9C044F53C9E5234E80B29";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", file));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes))).IsEqualTo(expected);
        using var memory = new MemoryStream(bytes);
        using var gzip = new GZipStream(memory, CompressionMode.Decompress);
        using var json = await JsonDocument.ParseAsync(gzip);
        var record = BrepConverter.FromSolidCoreRecord(json.RootElement.GetProperty("b2"));
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return record;
    }
}
