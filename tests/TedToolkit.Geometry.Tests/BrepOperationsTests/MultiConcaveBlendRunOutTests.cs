// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the independent-guide loop in solidcore-ops/src/blend.rs::blend_running_out.

using System.IO.Compression;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class MultiConcaveBlendRunOutTests
{
    /// <summary>Fills both mirrored concave guides over the clipped stock in either selection order.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_fill_two_independent_concave_guides_in_either_order(bool reverse)
    {
        const string fixture = "22821-round-concave-edge-ends-on-split-cove.bodies.json.gz";
        using var file = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", fixture));
        using var gzip = new GZipStream(file, CompressionMode.Decompress);
        using var document = JsonDocument.Parse(gzip);
        var source = BrepConverter.FromSolidCoreRecord(document.RootElement.GetProperty("b11"));
        var snapshot = JsonSerializer.Serialize(source);
        var stock = BrepConverter.ToKernel(source, validateTopology: true);
        // The pinned stock's mirror edges 9 and 21 are 20 mm apart and both end on the split cove.
        var west = FindGuide(stock, -10);
        var east = FindGuide(stock, 10);
        BrepEdgeId[] guides = reverse ? [east, west] : [west, east];

        await Assert.That(stock.TryPlanBlendRunOut(guides, BrepBlendRunOutKind.Chamfer, [2, 2], out var plans)).IsTrue();
        await Assert.That(plans.Select(plan => plan.Edge).SequenceEqual(guides)).IsTrue();
        await Assert.That(plans.All(plan => plan.IsConcave)).IsTrue();
        await Assert.That(plans[0].Inside.X + plans[1].Inside.X).IsEqualTo(0).Within(1e-8);
        await Assert.That(plans[0].Inside.Y).IsEqualTo(plans[1].Inside.Y).Within(1e-8);
        await Assert.That(plans[0].Inside.Z).IsEqualTo(plans[1].Inside.Z).Within(1e-8);

        var success = BrepOperations.TryBlendRunOut(source, guides, BrepBlendRunOutKind.Chamfer, [2, 2], out var completed, out var faces);
        await Assert.That(success).IsTrue();
        await Assert.That(completed).IsNotNull();
        await Assert.That(faces.Length).IsEqualTo(2);
        var result = BrepConverter.ToKernel(completed!, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        // A section of area sqrt(2) traverses 25.8 mm of stock on each side.
        var gain = 2 * 25.8 * Math.Sqrt(2);
        await Assert.That(result.GetVolume(1e-8) - stock.GetVolume(1e-8)).IsEqualTo(gain).Within(1e-5);

        var witnessed = new BrepFaceId[plans.Length];
        for (var i = 0; i < plans.Length; i++)
        {
            var plan = plans[i];
            var before = stock.ClassifyPoint(plan.Inside, tolerance: stock.Tolerance, bodyTolerance: stock.Tolerance);
            var after = result.ClassifyPoint(plan.Inside, tolerance: result.Tolerance, bodyTolerance: result.Tolerance);
            await Assert.That(before.Region is { } air && stock.GetRegion(air).IsVoid).IsTrue();
            await Assert.That(after.Region is { } material && !result.GetRegion(material).IsVoid).IsTrue();
            var matches = Enumerable.Range(0, result.Faces.Length).Select(index => new BrepFaceId(index)).Where(face =>
                result.TryGetFaceParametersAtPoint(face, plan.FacePoint, plan.Tolerance, out _)).ToArray();
            await Assert.That(matches.Length).IsEqualTo(1);
            witnessed[i] = matches[0];
            await Assert.That(result.GetFace(matches[0]).Surface.IsPlanar()).IsTrue();
        }
        await Assert.That(faces.SequenceEqual(witnessed.OrderBy(face => face.Index))).IsTrue();
        await Assert.That(faces[0].Index < faces[1].Index).IsTrue();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);
    }

    private static BrepEdgeId FindGuide(Brep body, double x) => new(Enumerable.Range(0, body.Edges.Length).Single(index =>
    {
        var edge = body.GetEdge(new(index));
        var midpoint = edge.Curve.Evaluate(edge.Interval.Midpoint);
        return midpoint.OffsetFrom(new(x, 7.906404023916752, 29)).Length < 1e-8;
    }));
}
