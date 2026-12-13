// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the single-edge chamfer_sides and chamfer_sides_facing cases in solidcore-ops/tests/blend.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeFacingOpenChamferTests
{
    [Test]
    [Arguments(0d, 1d, 19d)]
    [Arguments(-1d, 0d, 17d)]
    public async Task Should_place_the_first_setback_on_the_native_facing_support_of_the_box(double y, double z, double topWidth)
    {
        var stock = BrepPrimitives.CreateBox(Frame3d.Identity, 30, 20, 10);
        var input = BrepConverter.ToRecordWithRadialUses(stock);
        var snapshot = JsonSerializer.Serialize(input);
        var source = ReadStrict(input);
        var edge = Pick(source, new(15, 0, 10));
        if (!source.TryGetChamferSupports(edge, out var supports))
            throw new InvalidOperationException("The native box edge must have two original supports.");
        await Assert.That(new[] { supports.FirstOutwardNormal, supports.SecondOutwardNormal }.ToHashSet()
            .SetEquals([new Vector3d(0, 0, 1), new Vector3d(0, -1, 0)])).IsTrue();
        var top = supports.FirstOutwardNormal.Z == 1 ? supports.First : supports.Second;
        var front = top == supports.First ? supports.Second : supports.First;
        var first = z == 1 ? top : front;
        var size = ChamferSize.FromSetbacks(1, 3);
        await Assert.That(ExactRoundBuilder.TryInsertOpenChamfer(source, edge, first, size, out var kernel, out var added)).IsTrue();
        if (kernel is null)
            throw new InvalidOperationException("The named kernel path must accept the ordinary native box.");
        await Assert.That(BrepOperations.TryChamferOpenEdge(input, new BrepChamferRequest(edge, first, size), out var named, out var namedFace))
            .IsTrue();
        await Assert.That(BrepOperations.TryChamferOpenEdgeFacing(input, edge, new(0, y, z), size, out var result, out var facingFace)).IsTrue();
        await Assert.That(facingFace).IsEqualTo(namedFace);
        await Assert.That(facingFace).IsEqualTo(added);
        await Assert.That(facingFace).IsEqualTo(new BrepFaceId(source.Faces.Length));
        var expected = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(kernel));
        await Assert.That(JsonSerializer.Serialize(named)).IsEqualTo(expected);
        await Assert.That(JsonSerializer.Serialize(result)).IsEqualTo(expected);
        var exchange = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(result)) ??
            throw new InvalidOperationException("The bevel must survive portable exchange.");
        var body = ReadStrict(exchange);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(5955d).Within(1e-8);
        var topRail = body.GetFaceEdgeIds(facingFace).Intersect(body.GetFaceEdgeIds(top)).Single();
        var rail = body.GetEdge(topRail);
        await Assert.That(20 - rail.Curve.Evaluate(rail.Interval.Midpoint).Y).IsEqualTo(topWidth).Within(1e-12);

        var selected = source.GetEdge(edge);
        var clippedReversed = 0;
        var heldReversed = 0;
        for (var i = 0; i < input.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            var before = source.GetEdge(id);
            var after = body.GetEdge(id);
            await Assert.That(exchange.Edges[i].IsRayTraversalReversed).IsEqualTo(input.Edges[i].IsRayTraversalReversed);
            await Assert.That(after.Interval).IsEqualTo(before.Interval);
            await Assert.That(body.TryBoundEdgeTrimGap(id, 1e-8, out _)).IsTrue();
            if (id == edge)
                continue;
            var clipped = before.StartVertex == selected.StartVertex || before.StartVertex == selected.EndVertex ||
                before.EndVertex == selected.StartVertex || before.EndVertex == selected.EndVertex;
            if (clipped)
            {
                var originalDirection = before.Curve.Evaluate(before.Interval.Max).OffsetFrom(before.Curve.Evaluate(before.Interval.Min));
                var heldDirection = after.Curve.Evaluate(after.Interval.Max).OffsetFrom(after.Curve.Evaluate(after.Interval.Min));
                await Assert.That(originalDirection.Cross(heldDirection).Length).IsEqualTo(0d);
                await Assert.That(originalDirection.Dot(heldDirection)).IsGreaterThan(0d);
                if (input.Edges[i].IsRayTraversalReversed)
                    clippedReversed++;
            }
            else
            {
                await Assert.That(JsonSerializer.Serialize(exchange.Edges[i].Curve)).IsEqualTo(JsonSerializer.Serialize(input.Edges[i].Curve));
                if (input.Edges[i].IsRayTraversalReversed)
                    heldReversed++;
            }
        }
        await Assert.That((clippedReversed, heldReversed)).IsEqualTo((2, 4));
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    [Test]
    public async Task Should_choose_the_forward_material_use_when_both_box_supports_face_the_same_amount()
    {
        var stock = BrepPrimitives.CreateBox(Frame3d.Identity, 30, 20, 10);
        var input = BrepConverter.ToRecordWithRadialUses(stock);
        var edge = Pick(stock, new(15, 0, 10));
        var snapshot = JsonSerializer.Serialize(input);
        var source = ReadStrict(input);
        var direction = new Vector3d(1, 0, 0);
        if (!source.TryGetChamferSupports(edge, out var supports))
            throw new InvalidOperationException("The original edge must supply both normals.");
        await Assert.That((supports.FirstOutwardNormal.Dot(direction), supports.SecondOutwardNormal.Dot(direction))).IsEqualTo((0d, 0d));
        var top = new BrepFaceId(1);
        var front = new BrepFaceId(4);
        await Assert.That(supports.First).IsEqualTo(top);
        await Assert.That(supports.Second).IsEqualTo(front);
        var material = source.Shells.ToArray().Single(shell => !source.GetRegion(shell.Region).IsVoid);
        var forward = source.GetRadialEdgeUses(edge).ToArray().Single(use =>
            !(use.IsUpper ^ material.Faces.ToArray().Single(side => side.Face == use.Face).IsReversed));
        await Assert.That(forward.Face).IsEqualTo(front);

        var size = ChamferSize.FromSetbacks(1, 3);
        await Assert.That(BrepOperations.TryChamferOpenEdgeFacing(input, edge, direction, size, out var result, out var face)).IsTrue();
        await Assert.That(BrepOperations.TryChamferOpenEdge(input, new BrepChamferRequest(edge, front, size), out var named, out var namedFace))
            .IsTrue();
        await Assert.That(face).IsEqualTo(namedFace);
        await Assert.That(JsonSerializer.Serialize(result)).IsEqualTo(JsonSerializer.Serialize(named));
        var exchange = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(result)) ??
            throw new InvalidOperationException("The tied facing result must survive portable exchange.");
        var body = ReadStrict(exchange);
        var rail = body.GetEdge(body.GetFaceEdgeIds(face).Intersect(body.GetFaceEdgeIds(top)).Single());
        await Assert.That(20 - rail.Curve.Evaluate(rail.Interval.Midpoint).Y).IsEqualTo(17d).Within(1e-12);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(5955d).Within(1e-8);
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    [Test]
    public async Task Should_keep_the_existing_sheet_scope_when_both_supports_face_the_same_amount()
    {
        var input = ReadSheet();
        var snapshot = JsonSerializer.Serialize(input);
        var source = ReadStrict(input);
        var edge = Pick(source, new(0, 0, 5));
        var direction = new Vector3d(0, 0, 1);
        if (!source.TryGetChamferSupports(edge, out var supports))
            throw new InvalidOperationException("The sheet must supply the two side normals.");
        await Assert.That((supports.FirstOutwardNormal.Dot(direction), supports.SecondOutwardNormal.Dot(direction))).IsEqualTo((0d, 0d));
        await Assert.That(BrepOperations.TryChamferOpenEdgeFacing(input, edge, direction, ChamferSize.FromSetbacks(5, 6),
            out var unsupported, out _)).IsFalse();
        await Assert.That(unsupported).IsNull();
        await Assert.That(BrepOperations.TryChamferOpenEdgeFacing(input, edge, direction, ChamferSize.FromSetbacks(5, 5),
            out var sheet, out _)).IsTrue();
        await Assert.That(BrepOperations.TryChamferOpenEdge(input, edge, 5, out var ordinary, out _, out _)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(sheet)).IsEqualTo(JsonSerializer.Serialize(ordinary));
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    [Test]
    [Arguments(2d)]
    [Arguments(5d)]
    [Arguments(9d)]
    [Arguments(20d)]
    public async Task Should_publish_the_native_equal_setback_sheet_for_the_facing_or_explicit_support(double setback)
    {
        var input = ReadSheet();
        var snapshot = JsonSerializer.Serialize(input);
        var source = ReadStrict(input);
        var edge = Pick(source, new(0, 0, 5));
        if (!source.TryGetChamferSupports(edge, out var supports))
            throw new InvalidOperationException("The original sheet ruling must supply two outward directions.");
        var direction = new Vector3d(1, 0, 0);
        var first = supports.FirstOutwardNormal.Dot(direction);
        var second = supports.SecondOutwardNormal.Dot(direction);
        await Assert.That(Math.Max(first, second)).IsEqualTo(0d);
        await Assert.That(Math.Min(first, second)).IsEqualTo(-1d);
        var support = second > first ? supports.Second : supports.First;
        var size = ChamferSize.FromSetbacks(setback, setback);
        await Assert.That(BrepOperations.TryChamferOpenEdgeFacing(input, edge, direction, size, out var result, out var face)).IsTrue();
        await Assert.That(BrepOperations.TryChamferOpenEdge(input, new BrepChamferRequest(edge, support, size), out var named, out var namedFace))
            .IsTrue();
        await Assert.That(face).IsEqualTo(namedFace);
        await Assert.That(JsonSerializer.Serialize(result)).IsEqualTo(JsonSerializer.Serialize(named));
        var exchange = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(result)) ??
            throw new InvalidOperationException("The sheet bevel must survive portable exchange.");
        var body = ReadStrict(exchange);
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((0, 0));
        await Assert.That(body.Shells.Length).IsEqualTo(2);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.GetSurfaceArea(1e-9))
            .IsEqualTo(source.GetSurfaceArea(1e-9) + (Math.Sqrt(2) - 2) * 10 * setback).Within(1e-8);
        var held = Enumerable.Range(0, input.Shells.Length).Single(i => input.Shells[i].Faces.Select(use => use.Face).Distinct().Count() == 1);
        await Assert.That(JsonSerializer.Serialize(exchange.Shells[held])).IsEqualTo(JsonSerializer.Serialize(input.Shells[held]));
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    [Test]
    [Arguments(0d, 0d, 0d)]
    [Arguments(double.NaN, 0d, 1d)]
    [Arguments(0d, double.PositiveInfinity, 0d)]
    public async Task Should_reject_a_zero_or_nonfinite_direction_without_editing_the_native_box(double x, double y, double z)
    {
        var stock = BrepPrimitives.CreateBox(Frame3d.Identity, 30, 20, 10);
        var input = BrepConverter.ToRecordWithRadialUses(stock);
        var snapshot = JsonSerializer.Serialize(input);
        var edge = Pick(stock, new(15, 0, 10));
        await Assert.That(() => BrepOperations.TryChamferOpenEdgeFacing(input, edge, new(x, y, z), ChamferSize.FromSetbacks(1, 3),
            out _, out _)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    private static BrepRecord ReadSheet()
    {
        var square = BrepPrimitives.CreateLinearSweep([
            Line(0, 0, 80, 0), Line(80, 0, 80, 80), Line(80, 80, 0, 80), Line(0, 80, 0, 0),
        ], new(0, 0, 1), 10, capEnds: false);
        var circle = new CircularArc3d(new(Frame3d.Identity.Translate(new(35, 35, 0)), 15), 0, Math.Tau).ToBSplineCurve();
        var inner = BrepPrimitives.CreateLinearSweep([circle], new(0, 0, 1), 10, capEnds: false);
        return BrepOperations.Sew([BrepConverter.ToRecordWithRadialUses(square), BrepConverter.ToRecordWithRadialUses(inner)], 1e-6).Body;

        static BSplineCurve Line(double x0, double y0, double x1, double y1) =>
            new LineSegment3d(new(x0, y0, 0), new(x1, y1, 0)).ToBSplineCurve();
    }

    private static Brep ReadStrict(BrepRecord record)
    {
        BrepConverter.ValidateRecord(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(record, validateTopology: true);
    }

    private static BrepEdgeId Pick(Brep body, Point3d point) => body.ClosestEdgeTo(point)?.Edge ??
        throw new InvalidOperationException("The selected original edge must remain available.");
}
