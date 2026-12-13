// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class SphericalSeamSheetThickeningTests
{
    /// <summary>Thickens both archived #23077 patches while retaining one shared meridian on each skin.</summary>
    [Test]
    [Arguments(50d, "-r50", "5E95F48533826E15DA2AD384B587E7E92B0D242068346135B0EA2DB44C3EE3FC")]
    [Arguments(52.5d, "", "653ABA18406454A0FDA3036902FED9F4B63973BBEEA9DC519923D1F59E15BF31")]
    public async Task Should_thicken_both_spherical_charts_without_extending_their_supports(double radius, string suffix, string sha)
    {
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference",
            $"23077-thicken-sphere-patch-across-its-seam{suffix}.bodies.json.gz"));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes))).IsEqualTo(sha);
        using var compressed = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var archive = await JsonDocument.ParseAsync(compressed);
        var stock = BrepConverter.FromSolidCoreRecord(archive.RootElement.GetProperty("b0"));
        stock.ValidateTopology(requireMatchingTrimParameters: true);
        var sheet = BrepConverter.ToKernel(stock, validateTopology: true);
        var before = JsonSerializer.Serialize(stock);
        await Assert.That(sheet.IsOrientedSheet).IsTrue();
        await Assert.That((sheet.Faces.Length, sheet.Edges.Length, sheet.Vertices.Length)).IsEqualTo((2, 3, 2));
        var heldSeam = Enumerable.Range(0, sheet.Edges.Length).Select(i => new BrepEdgeId(i))
            .Single(id => sheet.GetRadialEdgeUses(id).Length == 2);

        const double thickness = .03;
        var output = BrepOperations.ThickenSheet(stock, thickness);
        output.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(output, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(before);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((6, 8, 4));

        var sourceSphere = (SphereFaceLabel)sheet.Faces[0].SurfaceLabel!;
        var skin = body.Faces.ToArray().Where(face => face.SurfaceLabel is SphereFaceLabel).ToArray();
        await Assert.That(skin.Length).IsEqualTo(4);
        foreach (var original in sheet.Faces.ToArray())
        {
            var charts = skin.Where(face => face.ModeledDomain == original.ModeledDomain)
                .OrderBy(face => ((SphereFaceLabel)face.SurfaceLabel!).Radius).ToArray();
            await Assert.That(charts.Length).IsEqualTo(2);
            for (var i = 0; i < charts.Length; i++)
            {
                var sphere = (SphereFaceLabel)charts[i].SurfaceLabel!;
                await Assert.That(sphere.Radius).IsEqualTo(radius + i * thickness).Within(1e-10);
                await Assert.That(sphere.Frame.Origin.OffsetFrom(sourceSphere.Frame.Origin).Length).IsLessThan(1e-10);
                await Assert.That(charts[i].NurbsForm.KnotsU.ToArray()).IsEquivalentTo(original.NurbsForm.KnotsU.ToArray());
                await Assert.That(charts[i].NurbsForm.KnotsV.ToArray()).IsEquivalentTo(original.NurbsForm.KnotsV.ToArray());
            }
            await Assert.That(charts[0].NurbsForm.ControlPoints.SequenceEqual(original.NurbsForm.ControlPoints)).IsTrue();
        }

        var seams = Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).Where(id =>
        {
            var uses = body.GetRadialEdgeUses(id);
            return uses.Length == 2 && body.GetFace(uses[0].Face).SurfaceLabel is SphereFaceLabel a &&
                body.GetFace(uses[1].Face).SurfaceLabel is SphereFaceLabel b && a == b;
        }).ToArray();
        await Assert.That(seams.Length).IsEqualTo(2);
        foreach (var id in seams)
        {
            await Assert.That(body.GetEdge(id).Interval).IsEqualTo(sheet.GetEdge(heldSeam).Interval);
            var uses = body.GetRadialEdgeUses(id).ToArray();
            foreach (var use in uses)
            {
                var owner = body.GetFace(use.Face);
                var trim = body.GetLoop(owner.Loops[use.LoopIndex]).Edges.ToArray().Single(edge => edge.Edge == id);
                var chartU = owner.ModeledDomain!.Value.U.Min == 0 ? 0 : 1;
                var t = body.GetEdge(id).Interval.Midpoint;
                var uv = trim.ParameterCurve.Evaluate(t);
                await Assert.That(uv.X).IsEqualTo(chartU);
                await Assert.That(uv.Y).IsEqualTo(t).Within(1e-15);
            }
        }

        // The independent pinned rig uses the difference of volumes of two spherical sectors.
        var capSine = 2.655 / radius;
        var oneMinusCosine = capSine * capSine / (1 + Math.Sqrt(1 - capSine * capSine));
        var cubedDifference = thickness * (3 * radius * radius + 3 * radius * thickness + thickness * thickness);
        var expected = 2 * Math.PI * oneMinusCosine * cubedDifference / 3;
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(expected).Within(expected * 1.7e-5);
    }
}
