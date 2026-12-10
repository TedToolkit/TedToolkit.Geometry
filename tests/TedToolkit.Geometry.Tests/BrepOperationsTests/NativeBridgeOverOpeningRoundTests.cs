// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeBridgeOverOpeningRoundTests
{
    /// <summary>Clips the native WR-696 R6 round at the far support and retains the bridge above its through slot.</summary>
    [Test]
    public async Task Should_round_past_the_back_rim_and_keep_one_bridge()
    {
        var (stock, guide) = ReadStock();
        var before = JsonSerializer.Serialize(stock);

        var accepted = BrepOperations.TryRoundSelectedEdges(stock, [new(guide, 6)], out var result, out var made);

        await Assert.That(accepted).IsTrue();
        await Assert.That(made.Length).IsEqualTo(1);
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(before);
        var body = await CheckBridgeResult(stock, result!, made, 6);
        await Assert.That(IsMaterial(body, new(10, 3.7, 9.2))).IsTrue();
        await Assert.That(IsMaterial(body, new(10, 3.7, 8.9))).IsFalse();
        await Assert.That(IsMaterial(body, new(10, .25, 9.2))).IsFalse();
    }

    /// <summary>Reports the native R9 fit on the original guide and builds the returned radius through the ordinary operation.</summary>
    [Test]
    public async Task Should_report_the_native_cut_fit_and_accept_its_retry()
    {
        const double fit = 7.8184271464117412;
        var (stock, guide) = ReadStock();
        var before = JsonSerializer.Serialize(stock);

        var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(stock, [new(guide, 9)], out var absent, out var noFaces,
            out var refusal);

        await Assert.That(accepted).IsFalse();
        await Assert.That(absent).IsNull();
        await Assert.That(noFaces.Length).IsEqualTo(0);
        var cut = refusal as BrepSelectedRoundRefusal.CutsThePart ??
            throw new InvalidOperationException("The native R9 round must report its bridge fit.");
        await Assert.That(cut.Edge).IsEqualTo(guide);
        await Assert.That(cut.FitRadius).IsEqualTo(fit);

        var authored = stock with
        {
            Edges = stock.Edges.SetItem(guide.Index, stock.Edges[guide.Index] with { Tolerance = 1e-5 }),
        };
        await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(authored, [new(guide, 9)], out _, out _,
            out var authoredRefusal)).IsFalse();
        await Assert.That(authoredRefusal).IsEqualTo(refusal);

        var acceptedRetry = BrepOperations.TryRoundSelectedEdges(stock, [new(guide, cut.FitRadius)], out var rounded, out var made);
        await Assert.That(acceptedRetry).IsTrue();
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(before);
        await CheckBridgeResult(stock, rounded!, made, cut.FitRadius);
    }

    private static async Task<Brep> CheckBridgeResult(BrepRecord stock, BrepRecord result, ImmutableArray<BrepFaceId> made, double radius)
    {
        await Assert.That(made.Length).IsEqualTo(1);
        var portable = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(result))!;
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length)).IsEqualTo((11, 27, 18, 11));
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        var cylinder = body.GetFace(made[0]).SurfaceLabel as CylinderFaceLabel;
        await Assert.That(cylinder).IsNotNull();
        await Assert.That(cylinder!.Radius).IsEqualTo(radius);
        await Assert.That(body.Faces.ToArray().Count(face => face.Plane is { } plane &&
            plane.Origin.Z == 0 && plane.AxisU.Z == 0 && plane.AxisV.Z == 0)).IsEqualTo(2);

        var original = BrepConverter.ToKernel(stock, validateTopology: true);
        var held = original.Edges.ToArray().Where(edge => IsHeldBridgeEdge(original, edge)).ToArray();
        var resultEdges = body.Edges.ToArray();
        await Assert.That(held.Length).IsEqualTo(11);
        foreach (var edge in held)
            await Assert.That(resultEdges.Count(candidate => Equals(candidate.Curve, edge.Curve) &&
                candidate.Interval == edge.Interval && candidate.Tolerance == edge.Tolerance)).IsEqualTo(1);

        var sourceRoofSides = original.Edges.ToArray().Where(edge => edge.Curve is LineSegment3d line &&
            line.Start.Z == 9 && line.End.Z == 9 && line.Start.X == line.End.X &&
            Math.Min(line.Start.Y, line.End.Y) == -1 && Math.Max(line.Start.Y, line.End.Y) == 5).ToArray();
        await Assert.That(sourceRoofSides.Length).IsEqualTo(2);
        foreach (var side in sourceRoofSides)
        {
            var retained = resultEdges.Single(edge => Equals(edge.Curve, side.Curve) && edge.Tolerance == side.Tolerance);
            var raw = (LineSegment3d)side.Curve;
            await Assert.That(raw.Start.Y > raw.End.Y
                ? retained.Interval.Min == side.Interval.Min && retained.Interval.Max < side.Interval.Max
                : retained.Interval.Min > side.Interval.Min && retained.Interval.Max == side.Interval.Max).IsTrue();
        }

        var q = Math.Sqrt(4 * (2 * radius - 4));
        var fullLoss = Integral(q) + 4 * (radius - q);
        var overSlotLoss = fullLoss - Integral(radius - 1);
        var expected = 656 - 16 * fullLoss - 4 * overSlotLoss;
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(expected).Within(1e-5);
        return body;

        double Integral(double t) => radius * t - .5 * t * Math.Sqrt(radius * radius - t * t) -
            .5 * radius * radius * Math.Asin(t / radius);
    }

    /// <summary>Leaves the open analytic crossing bound without a result or a proved cut diagnosis.</summary>
    [Test]
    public async Task Should_leave_the_exact_crossing_bound_unclassified()
    {
        var (stock, guide) = ReadStock();
        var before = JsonSerializer.Serialize(stock);
        var threshold = 5 + 2 * Math.Sqrt(2);

        var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(stock, [new(guide, threshold)], out var result,
            out var made, out var refusal);

        await Assert.That(accepted).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(made.Length).IsEqualTo(0);
        await Assert.That(refusal).IsNull();
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(before);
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

    private static bool IsHeldBridgeEdge(Brep body, BrepEdge edge)
    {
        var first = body.GetVertex(edge.StartVertex!.Value).Point;
        var last = body.GetVertex(edge.EndVertex!.Value).Point;
        Bounds3d back = new(8, 4, 0, 12, 4, 9);
        return first.Z == 0 && last.Z == 0 || back.Contains(first) && back.Contains(last);
    }

    private static bool IsMaterial(Brep body, Point3d point) =>
        body.ClassifyPoint(point, includeBoundary: false).Region is { } region &&
        body.GetRegion(region) is { IsExterior: false, IsVoid: false };

}
