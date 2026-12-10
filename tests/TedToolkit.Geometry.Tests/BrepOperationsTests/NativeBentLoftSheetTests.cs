// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeBentLoftSheetTests
{
    /// <summary>Thickens the archived #15513 sheet and keeps one shared edge on each skin with both intrinsic trim clocks.</summary>
    [Test]
    public async Task Should_preserve_both_seam_clocks_when_thickening_a_two_span_loft()
    {
        const double thickness = 250;
        const double nativeVolume = 281958824449.0699;
        const string sha = "F762399C6EF925ED28B91D42B1773E8172F1AB4D325637D06530F3884FA51F72";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference",
            "15513-thicken-two-span-loft-sheet-bent-seam-250.bodies.json.gz"));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes))).IsEqualTo(sha);
        using var compressed = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var archive = await JsonDocument.ParseAsync(compressed);
        var stock = BrepConverter.FromSolidCoreRecord(archive.RootElement.GetProperty("b1"));
        stock.ValidateTopology(requireMatchingTrimParameters: true);
        var sheet = BrepConverter.ToKernel(stock, validateTopology: true);
        var snapshot = JsonSerializer.Serialize(stock);
        await Assert.That(sheet.IsOrientedSheet).IsTrue();
        await Assert.That((sheet.Faces.Length, sheet.Edges.Length, sheet.Vertices.Length)).IsEqualTo((2, 7, 6));
        var authored = sheet.Shells[0].AuthoredFaces.ToArray();
        await Assert.That(authored.Length).IsEqualTo(4);
        await Assert.That(authored.Take(2).All(side => side.IsReversed)).IsTrue();
        await Assert.That(authored.Skip(2).SequenceEqual(authored.Take(2).Select(side => side with { IsReversed = false }))).IsTrue();
        var source = FindSeam(sheet, [new(0), new(1)]);
        var clock = sheet.GetEdge(source).Interval;
        var sourceCurve = (BSplineCurve)sheet.GetEdge(source).Curve;
        var sourceTrims = ReadTrims(sheet, source);
        for (var side = 0; side < 2; side++)
        {
            var form = sheet.Faces[side].NurbsForm;
            var row = 3 * side;
            await Assert.That(form.ControlPoints[row]).IsEqualTo(sourceCurve.ControlPoints[0]);
            await Assert.That(form.ControlPoints[row + 4]).IsEqualTo(sourceCurve.ControlPoints[^1]);
            await Assert.That(sourceTrims[side].ParameterCurve.Evaluate(clock.Midpoint)).IsEqualTo(new Point3d(.5, side, 0));
        }

        var record = BrepOperations.ThickenSheet(stock, thickness);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(snapshot);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((10, 20, 12));
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(nativeVolume).Within(nativeVolume * 1e-7);

        var faceIds = Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i)).ToArray();
        var heldFaces = sheet.Faces.ToArray().Select(original => faceIds.Single(candidate =>
        {
            var actual = body.GetFace(candidate).NurbsForm;
            var expected = original.NurbsForm;
            return actual.ControlPoints.SequenceEqual(expected.ControlPoints) &&
                actual.KnotsU.SequenceEqual(expected.KnotsU) && actual.KnotsV.SequenceEqual(expected.KnotsV) &&
                actual.Weights.SequenceEqual(expected.Weights);
        })).ToArray();
        var kept = FindSeam(body, heldFaces);
        var keptCurve = (BSplineCurve)body.GetEdge(kept).Curve;
        await Assert.That(body.GetEdge(kept).Interval).IsEqualTo(clock);
        await Assert.That(keptCurve.ControlPoints.SequenceEqual(sourceCurve.ControlPoints) &&
            keptCurve.Knots.SequenceEqual(sourceCurve.Knots) && keptCurve.Weights.SequenceEqual(sourceCurve.Weights)).IsTrue();
        var keptTrims = ReadTrims(body, kept);

        var walls = new HashSet<BrepFaceId>();
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var uses = body.GetRadialEdgeUses(new(i)).ToArray();
            if (uses.Length == 2 && uses.Count(use => heldFaces.Contains(use.Face)) == 1)
                walls.Add(uses.Single(use => !heldFaces.Contains(use.Face)).Face);
        }
        await Assert.That(walls.Count).IsEqualTo(6);
        var offsetFaces = faceIds.Where(id => !heldFaces.Contains(id) && !walls.Contains(id)).ToArray();
        var offset = FindSeam(body, offsetFaces);
        var offsetTrims = ReadTrims(body, offset);
        await Assert.That(body.GetEdge(offset).Interval).IsEqualTo(clock);
        await Assert.That(keptTrims[0].IsReversed ^ keptTrims[1].IsReversed).IsTrue();
        await Assert.That(offsetTrims[0].IsReversed ^ offsetTrims[1].IsReversed).IsTrue();

        for (var side = 0; side < 2; side++)
        {
            var held = keptTrims[side].ParameterCurve;
            var shifted = offsetTrims[side].ParameterCurve;
            await Assert.That(new ParameterInterval(held.DomainStart, held.DomainEnd)).IsEqualTo(clock);
            await Assert.That(new ParameterInterval(shifted.DomainStart, shifted.DomainEnd)).IsEqualTo(clock);
            foreach (var at in new[] { clock.Min, clock.Midpoint, clock.Max })
                await Assert.That(held.Evaluate(at)).IsEqualTo(sourceTrims[side].ParameterCurve.Evaluate(at));
            await Assert.That(shifted.Evaluate(clock.Min)).IsEqualTo(new Point3d(0, side, 0));
            await Assert.That(shifted.Evaluate(clock.Max)).IsEqualTo(new Point3d(1, side, 0));
        }
        var first = offsetTrims[0].ParameterCurve.Evaluate(clock.Midpoint);
        var second = offsetTrims[1].ParameterCurve.Evaluate(clock.Midpoint);
        await Assert.That(first.Y < 0 && second.Y > 1 && Math.Abs(first.X - second.X) > 1e-6).IsTrue();
    }

    private static BrepEdgeId FindSeam(Brep body, BrepFaceId[] skin) =>
        Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
        {
            var uses = body.GetRadialEdgeUses(id).ToArray();
            return uses.Length == 2 && uses[0].Face != uses[1].Face && uses.All(use => skin.Contains(use.Face));
        });

    private static BrepTrim[] ReadTrims(Brep body, BrepEdgeId edge)
    {
        var range = body.GetEdge(edge).Interval;
        return body.GetRadialEdgeUses(edge).ToArray().Select(use =>
            body.GetLoop(body.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex))
            .OrderBy(trim => trim.ParameterCurve.Evaluate(range.Min).Y).ToArray();
    }
}
