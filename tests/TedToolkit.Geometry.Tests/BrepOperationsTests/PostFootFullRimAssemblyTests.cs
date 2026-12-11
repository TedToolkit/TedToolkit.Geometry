// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the successful R5 retry in post_foot_blends_leave_the_body_intact_when_the_opening_is_too_short.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class PostFootFullRimAssemblyTests
{
    private const double Tolerance = 5e-7;

    [Test]
    [Arguments(false, false)]
    [Arguments(true, false)]
    [Arguments(false, true)]
    public async Task Should_end_at_the_two_original_opening_vertices_when_r5_consumes_both_rims(bool reverse, bool attributed)
    {
        var input = ReadStock(obstructed: false);
        var stock = BrepConverter.ToKernel(input, validateTopology: true);
        var qx = FindVertex(stock, new(15, 10, 4));
        var qy = FindVertex(stock, new(10, 15, 4));
        var heldVertical = Pick(stock, new(15, 10, 2));
        var mass = new MassAttributeRecord(2, .5);
        if (attributed)
        {
            input = input with
            {
                Vertices = input.Vertices.SetItem(qx.Index, input.Vertices[qx.Index] with { MassAttribute = mass }),
                Edges = input.Edges.SetItem(heldVertical.Index, input.Edges[heldVertical.Index] with { MassAttribute = mass }),
            };
            stock = BrepConverter.ToKernel(input, validateTopology: true);
        }
        var snapshot = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock));
        var (first, second) = Select(stock, 5, reverse);
        var accepted = stock.TryAssemblePostFootSeparateEnds(first, second, Tolerance, default, out var made, out var added);
        await Assert.That(accepted).IsTrue();
        if (made is null)
            throw new InvalidOperationException("The full opening rims must close on their existing cut vertices.");
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock))).IsEqualTo(snapshot);
        await Assert.That((made.Faces.Length, made.Edges.Length, made.Vertices.Length, made.Loops.Length)).IsEqualTo((15, 38, 24, 16));
        await Assert.That(added.SequenceEqual([new BrepFaceId(13), new BrepFaceId(14)])).IsTrue();
        await Assert.That(made.GetVertex(qx).Point).IsEqualTo(new Point3d(15, 10, 4));
        await Assert.That(made.GetVertex(qy).Point).IsEqualTo(new Point3d(10, 15, 4));
        var p = FindVertex(made, new(10, 10, 9));
        var w = FindVertex(stock, new(10, 10, 4));
        await Assert.That(FindVertex(made, new(10, 10, 4))).IsEqualTo(w);

        await CheckRim(new(12.5, 10, 4), qx, reverse ? added[1] : added[0]);
        await CheckRim(new(10, 12.5, 4), qy, reverse ? added[0] : added[1]);
        await CheckHeld(new(15, 12.5, 4));
        await CheckHeld(new(12.5, 15, 4));
        await CheckHeld(new(15, 10, 2));
        await CheckHeld(new(10, 15, 2));
        await CheckHeld(new(10, 10, 2));

        var record = BrepConverter.ToRecordWithRadialUses(made);
        BrepConverter.ValidateRecord(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var solid = BrepConverter.ToKernel(record, validateTopology: true);
        var validation = solid.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validation.IsValid).IsTrue().Because(string.Join(" | ", validation.Findings));
        await Assert.That(solid.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(solid.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(solid.GetVolume(1e-9)).IsEqualTo(13400d - 125 * Math.PI).Within(3e-6);
        if (attributed)
        {
            await Assert.That(record.Vertices[qx.Index].MassAttribute).IsEqualTo((MassAttributeRecord?)mass);
            await Assert.That(record.Edges[heldVertical.Index].MassAttribute).IsEqualTo((MassAttributeRecord?)mass);
        }

        async Task CheckRim(Point3d pick, BrepVertexId q, BrepFaceId cylinder)
        {
            var id = Pick(stock, pick);
            var sourceSides = stock.GetRadialEdgeUses(id).ToArray();
            var floor = sourceSides.Single(use => Math.Abs(stock.GetFace(use.Face).Plane!.Normal.Z) == 1).Face;
            var opening = sourceSides.Single(use => use.Face != floor).Face;
            var target = made.GetEdge(id);
            await Assert.That(target.StartVertex).IsEqualTo((BrepVertexId?)q);
            await Assert.That(target.EndVertex).IsEqualTo((BrepVertexId?)p);
            await Assert.That(target.Curve is BSplineCurve { Degree: 2 }).IsTrue();
            await Assert.That(made.GetFaceEdgeIds(floor).Contains(id)).IsFalse();
            await Assert.That(made.GetFace(opening).Plane).IsSameReferenceAs(stock.GetFace(opening).Plane);
            await Assert.That(made.GetRadialEdgeUses(id).ToArray().Select(use => use.Face).ToHashSet().SetEquals([opening, cylinder])).IsTrue();
            await Assert.That(made.TryBoundEdgeTrimGap(id, Tolerance, out _)).IsTrue();
            var label = made.GetFace(cylinder).SurfaceLabel as CylinderFaceLabel ??
                throw new InvalidOperationException("The end must bound an exact R5 cylinder.");
            var sample = target.Curve.Evaluate(target.Interval.Midpoint);
            await Assert.That(sample.OffsetFrom(label.Frame.Origin).Cross(label.Frame.ZAxis).Length).IsEqualTo(5d).Within(1e-9);
        }

        async Task CheckHeld(Point3d point)
        {
            var id = Pick(stock, point);
            await Assert.That(made.GetEdge(id)).IsEqualTo(stock.GetEdge(id));
            foreach (var sourceUse in stock.GetRadialEdgeUses(id).ToArray())
            {
                var targetUse = made.GetRadialEdgeUses(id).ToArray().Single(use => use.Face == sourceUse.Face);
                await Assert.That(targetUse.IsUpper).IsEqualTo(sourceUse.IsUpper);
                await Assert.That(Trim(made, targetUse)).IsSameReferenceAs(Trim(stock, sourceUse));
            }
        }
    }

    [Test]
    [Arguments("obstructed", 5d)]
    [Arguments("attributed-rim", 5d)]
    [Arguments("over-limit", 6d)]
    public async Task Should_refuse_when_exact_rim_consumption_would_obstruct_or_drop_source_data(string scenario, double radius)
    {
        var input = ReadStock(obstructed: scenario == "obstructed");
        var stock = BrepConverter.ToKernel(input, validateTopology: true);
        if (scenario == "attributed-rim")
        {
            var edge = Pick(stock, new(12.5, 10, 4));
            input = input with { Edges = input.Edges.SetItem(edge.Index, input.Edges[edge.Index] with { MassAttribute = new(2, .5) }) };
            stock = BrepConverter.ToKernel(input, validateTopology: true);
        }
        var snapshot = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock));
        var (first, second) = Select(stock, radius, reverse: false);
        await Assert.That(stock.TryPreparePostFootSeparateEnds(first, second, Tolerance, default, out _)).IsEqualTo(radius == 5);
        await Assert.That(stock.TryAssemblePostFootSeparateEnds(first, second, Tolerance, default, out var made, out var faces)).IsFalse();
        await Assert.That(made).IsNull();
        await Assert.That(faces.Length).IsEqualTo(0);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock))).IsEqualTo(snapshot);
    }

    private static BrepRecord ReadStock(bool obstructed)
    {
        static Brep Box(Vector3d origin, double x, double y, double z) =>
            BrepPrimitives.CreateBox(Frame3d.Identity.Translate(origin), x, y, z);

        var post = Brep.Boolean(Box(default, 50, 50, 4), Box(new(0, 0, 4), 10, 10, 30), BrepBooleanOperation.Union);
        var stock = Brep.Boolean(post, Box(new(10, 10, -1), 5, 5, 6), BrepBooleanOperation.Difference);
        if (obstructed)
            stock = Brep.Boolean(stock, Box(new(10.5, 4, 4), 1, 2, 2), BrepBooleanOperation.Union);
        var record = BrepConverter.ToRecordWithRadialUses(stock);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return record;
    }

    private static (BrepEdgeRound First, BrepEdgeRound Second) Select(Brep stock, double radius, bool reverse)
    {
        var alongY = new BrepEdgeRound(Pick(stock, new(10, 5, 4)), radius);
        var alongX = new BrepEdgeRound(Pick(stock, new(5, 10, 4)), radius);
        return reverse ? (alongX, alongY) : (alongY, alongX);
    }

    private static ICurve3d Trim(Brep body, BrepEdgeUseReference use) =>
        body.GetLoop(body.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;

    private static BrepVertexId FindVertex(Brep body, Point3d point) => Enumerable.Range(0, body.Vertices.Length)
        .Select(i => new BrepVertexId(i)).Single(id => body.GetVertex(id).Point == point);

    private static BrepEdgeId Pick(Brep body, Point3d point) => Enumerable.Range(0, body.Edges.Length)
        .Select(i => new BrepEdgeId(i)).Single(id => body.ClosestPointOnEdge(id, point) is
            { Distance: <= 1e-8, EdgeParameter: { } t } && body.GetEdge(id).Interval is var range && range.Min < t && t < range.Max);
}
