// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class SplitJoinedExtrusionSheetTests
{
    /// <summary>Splits the native thin cup with the original three-patch sheet and keeps the picked chart's side order.</summary>
    [Test]
    public async Task Should_split_the_native_cup_with_the_joined_curved_sheet()
    {
        const string archiveName = "3830-split-cup-by-extended-spline-surface.bodies.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", archiveName));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("7A28E59D0C4763E9E4790A742FA38072A4129C9318607EFDDCA1C73DE74105DE");
        using var stream = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var archive = await JsonDocument.ParseAsync(stream);
        var stock = BrepConverter.FromSolidCoreRecord(archive.RootElement.GetProperty("b25"));
        var sheet = BrepConverter.FromSolidCoreRecord(archive.RootElement.GetProperty("b24"));
        var stockBefore = JsonSerializer.Serialize(stock);
        var sheetBefore = JsonSerializer.Serialize(sheet);
        var source = BrepConverter.ToKernel(stock, validateTopology: true);
        var tool = BrepConverter.ToKernel(sheet, validateTopology: true);
        await Assert.That(tool.Faces.Length).IsEqualTo(3);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid && tool.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();

        var parts = BrepOperations.SplitBodyBySheet(stock, sheet, new(2));
        await Assert.That(parts.HasValue).IsTrue();
        var (negativeRecord, positiveRecord) = parts!.Value;
        var negative = await ReadPart(negativeRecord, tool);
        var positive = await ReadPart(positiveRecord, tool);
        // Integrating the native cubic section against the two circular segment areas independently gives these volumes.
        var negativeVolume = negative.GetVolume(1e-6);
        var positiveVolume = positive.GetVolume(1e-6);
        await Assert.That(negativeVolume).IsEqualTo(1041.968547770).Within(.02);
        await Assert.That(positiveVolume).IsEqualTo(2306.969220957).Within(.02);
        await Assert.That(negativeVolume + positiveVolume).IsEqualTo(source.GetVolume(1e-6)).Within(.02);
        await Assert.That(negativeVolume + positiveVolume).IsEqualTo(3348.9377686825783).Within(.02);

        var negativeWitness = new Point3d(0, 14.5, 19);
        var positiveWitness = new Point3d(14.5, 0, 19);
        await Assert.That(Contains(negative, negativeWitness) && Contains(positive, positiveWitness)).IsTrue();
        await Assert.That(Contains(negative, positiveWitness) || Contains(positive, negativeWitness)).IsFalse();
        await Assert.That(negative.ClassifyPoint(new(14.5, 0, 30)).Location).IsEqualTo(BrepPointLocation.Face);
        await Assert.That(positive.ClassifyPoint(new(0, 0, 0)).Location).IsEqualTo(BrepPointLocation.Face);
        await Assert.That(positive.ClassifyPoint(new(0, 0, 1)).Location).IsEqualTo(BrepPointLocation.Face);
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(stockBefore);
        await Assert.That(JsonSerializer.Serialize(sheet)).IsEqualTo(sheetBefore);
    }

    private static async Task<Brep> ReadPart(BrepRecord record, Brep tool)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var part = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(part.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(part.CheckOutwardSolid().Status).IsEqualTo(BrepSolidCheckStatus.Outward);
        await Assert.That(part.GetMaterialCensus()).IsEqualTo((1, 0));
        var faces = part.Faces.ToArray();
        await Assert.That(faces.Count(face => EqualChart(face.NurbsForm, tool.Faces[0].NurbsForm))).IsEqualTo(1);
        await Assert.That(faces.Count(face => EqualChart(face.NurbsForm, tool.Faces[1].NurbsForm))).IsEqualTo(1);
        await Assert.That(faces.Any(face => EqualChart(face.NurbsForm, tool.Faces[2].NurbsForm))).IsFalse();
        return part;
    }

    private static bool Contains(Brep body, Point3d point) => body.ClassifyPoint(point).Region is { } region &&
        !body.GetRegion(region).IsVoid;

    private static bool EqualChart(BSplineSurface first, BSplineSurface second) =>
        first.DegreeU == second.DegreeU && first.DegreeV == second.DegreeV && first.ControlPoints.SequenceEqual(second.ControlPoints) &&
        first.Weights.SequenceEqual(second.Weights) && first.KnotsU.SequenceEqual(second.KnotsU) && first.KnotsV.SequenceEqual(second.KnotsV);
}
