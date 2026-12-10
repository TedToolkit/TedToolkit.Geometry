// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeBridgeOverOpeningChamferTests
{
    private const double Fit = 4.9900000000036382;

    /// <summary>Clips the native C4.5 bevel at the back rim and preserves the slot bridge.</summary>
    [Test]
    public async Task Should_chamfer_past_the_back_rim_and_keep_one_bridge()
    {
        var (stock, guide) = ReadStock();
        var before = JsonSerializer.Serialize(stock);
        var kernel = BrepConverter.ToKernel(stock, validateTopology: true);
        await Assert.That(ExactRoundBuilder.TryInsertOpenChamfer(kernel, guide, 4.5, out var direct, out var directFace)).IsTrue();
        await CheckResult(stock, BrepConverter.ToRecordWithRadialUses(direct!), directFace, 4.5, 480.5);

        await Assert.That(BrepOperations.TryChamferOpenEdge(stock, guide, 4.5, out var result, out var face, out var refusal)).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(JsonSerializer.Serialize(result)).IsEqualTo(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(direct!)));
        await Assert.That(face).IsEqualTo(directFace);
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(before);
    }

    /// <summary>Reports the native C6 cut-through fit on the original edge and accepts the returned setback.</summary>
    [Test]
    public async Task Should_report_the_native_chamfer_cut_fit_and_accept_its_retry()
    {
        var (stock, guide) = ReadStock();
        var before = JsonSerializer.Serialize(stock);
        await Assert.That(BrepOperations.TryChamferOpenEdge(stock, guide, 6, out var absent, out _, out var refusal)).IsFalse();
        await Assert.That(absent).IsNull();
        await Assert.That(refusal).IsEqualTo(new BrepChamferCutsThePartRefusal(guide, Fit));

        var retry = refusal!.Value.RetrySetback;
        await Assert.That(BrepOperations.TryChamferOpenEdge(stock, guide, retry, out var result, out var face, out var retryRefusal)).IsTrue();
        await Assert.That(retryRefusal).IsNull();
        await CheckResult(stock, result!, face, retry, 16 * (48 - 4 * retry) + 2 * (5 - retry) * (5 - retry));
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(before);
    }

    /// <summary>Refuses an unresolved exact bridge contact without reporting a positive retry diagnosis.</summary>
    [Test]
    public async Task Should_leave_the_exact_chamfer_crossing_bound_unclassified()
    {
        var (stock, guide) = ReadStock();
        var kernel = BrepConverter.ToKernel(stock, validateTopology: true);
        await Assert.That(ExactRoundBuilder.TryInsertOpenChamfer(kernel, guide, 5, out var result, out _, out var refusal)).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(refusal).IsNull();
    }

    private static async Task CheckResult(BrepRecord stock, BrepRecord result, BrepFaceId bevel, double setback, double expectedVolume)
    {
        var portable = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(result))!;
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length)).IsEqualTo((11, 27, 18, 11));
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(expectedVolume).Within(1e-8);

        var face = body.GetFace(bevel);
        await Assert.That(face.Plane).IsNotNull();
        await Assert.That(face.Surface.ControlPoints.ToArray().All(point =>
            Math.Abs(point.Z - (10 - setback + point.Y)) <= 1e-12)).IsTrue();
        var thickness = 5 - setback;
        await Assert.That(IsMaterial(body, new(10, 4 - thickness / 4, 9 + thickness / 4))).IsTrue();
        await Assert.That(IsMaterial(body, new(10, 4 - thickness * 1.5, 9 + thickness / 4))).IsFalse();

        var original = BrepConverter.ToKernel(stock, validateTopology: true);
        var held = original.Edges.ToArray().Where(edge => HoldsOriginalEdge(original, edge)).ToArray();
        var edges = body.Edges.ToArray();
        await Assert.That(held.Length).IsEqualTo(11);
        foreach (var edge in held)
            await Assert.That(edges.Count(candidate => Equals(candidate.Curve, edge.Curve) &&
                candidate.Interval == edge.Interval && candidate.Tolerance == edge.Tolerance)).IsEqualTo(1);

        var roofSides = original.Edges.ToArray().Where(edge => edge.Curve is LineSegment3d line &&
            line.Start.Z == 9 && line.End.Z == 9 && line.Start.X == line.End.X &&
            Math.Min(line.Start.Y, line.End.Y) == -1 && Math.Max(line.Start.Y, line.End.Y) == 5).ToArray();
        await Assert.That(roofSides.Length).IsEqualTo(2);
        foreach (var edge in roofSides)
        {
            var kept = edges.Single(candidate => Equals(candidate.Curve, edge.Curve) && candidate.Tolerance == edge.Tolerance);
            var raw = (LineSegment3d)edge.Curve;
            await Assert.That(raw.Start.Y > raw.End.Y
                ? kept.Interval.Min == edge.Interval.Min && kept.Interval.Max < edge.Interval.Max
                : kept.Interval.Min > edge.Interval.Min && kept.Interval.Max == edge.Interval.Max).IsTrue();
        }
    }

    private static (BrepRecord Stock, BrepEdgeId Guide) ReadStock()
    {
        var outer = BrepPrimitives.CreateBox(Frame3d.Identity, 20, 4, 10);
        var slot = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(8, -1, -1)), 4, 6, 10);
        var stock = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(outer),
            BrepConverter.ToRecordWithRadialUses(slot), BrepBooleanOperation.Difference);
        stock.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(stock, validateTopology: true);
        if (body.ClosestEdgeTo(new(2, 0, 10)) is not { Edge: { } edge, Distance: 0 })
            throw new InvalidOperationException("The WR-696 exterior roof edge was not found.");
        return (stock, edge);
    }

    private static bool HoldsOriginalEdge(Brep body, BrepEdge edge)
    {
        var a = body.GetVertex(edge.StartVertex!.Value).Point;
        var b = body.GetVertex(edge.EndVertex!.Value).Point;
        Bounds3d back = new(8, 4, 0, 12, 4, 9);
        return a.Z == 0 && b.Z == 0 || back.Contains(a) && back.Contains(b);
    }

    private static bool IsMaterial(Brep body, Point3d point) =>
        body.ClassifyPoint(point, includeBoundary: false).Region is { } region &&
        body.GetRegion(region) is { IsExterior: false, IsVoid: false };
}
