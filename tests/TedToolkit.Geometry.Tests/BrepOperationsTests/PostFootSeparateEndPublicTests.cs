// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the public round and obstruction from solidcore-ops/tests/blend.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class PostFootSeparateEndPublicTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_publish_two_r2_round_faces_in_selection_order(bool reverse)
    {
        var (body, record) = ReadStock(obstruction: false);
        var before = JsonSerializer.Serialize(record);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length)).IsEqualTo((13, 34, 22, 14));
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        var corner = FindVertex(body, new(10, 10, 4));
        await Assert.That(body.Edges.ToArray().Count(edge => edge.StartVertex == corner || edge.EndVertex == corner)).IsEqualTo(6);

        var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(record, Select(body, 2, reverse),
            out var rounded, out var faces, out var refusal);
        await Assert.That(accepted).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(before);
        if (rounded is null)
            throw new InvalidOperationException("The complete pair must publish together.");

        var read = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(rounded)) ??
            throw new InvalidOperationException("The rounded body must reconstruct from a portable record.");
        read.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(read, validateTopology: true);
        await Assert.That(faces.SequenceEqual([new BrepFaceId(13), new BrepFaceId(14)])).IsTrue();
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(result.GetVolume(1e-9)).IsEqualTo(12980 - 20 * Math.PI).Within(2e-6);
        await Assert.That(FindVertex(result, new(10, 10, 4))).IsEqualTo(corner);
        await CheckRound(faces[0], alongY: !reverse);
        await CheckRound(faces[1], alongY: reverse);
        await Assert.That(result.ClassifyPoint(new(10.25, 10.25, 2), includeBoundary: false).Region is { } exterior &&
            result.GetRegion(exterior).IsExterior).IsTrue();

        async Task CheckRound(BrepFaceId id, bool alongY)
        {
            var cylinder = result.GetFace(id).SurfaceLabel as CylinderFaceLabel ??
                throw new InvalidOperationException("Each selected guide must give its own exact cylinder.");
            await Assert.That(cylinder.Radius).IsEqualTo(2d);
            await Assert.That(Math.Abs(alongY ? cylinder.Frame.ZAxis.Y : cylinder.Frame.ZAxis.X)).IsEqualTo(1d);
        }
    }

    [Test]
    [Arguments(true, 4.2d)]
    [Arguments(false, 6d)]
    public async Task Should_refuse_an_obstructed_or_unavailable_end_without_publishing(bool obstruction, double radius)
    {
        var (body, record) = ReadStock(obstruction);
        var before = JsonSerializer.Serialize(record);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        var corner = FindVertex(body, new(10, 10, 4));
        await Assert.That(body.Edges.ToArray().Count(edge => edge.StartVertex == corner || edge.EndVertex == corner)).IsEqualTo(6);
        foreach (var reverse in new[] { false, true })
        {
            var accepted = BrepOperations.TryRoundSelectedEdges(record, Select(body, radius, reverse), out var rounded, out var faces);
            await Assert.That(accepted).IsFalse();
            await Assert.That(rounded).IsNull();
            await Assert.That(faces.IsEmpty).IsTrue();
            await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(before);
        }
    }

    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_preserve_a_held_attribute_and_refuse_to_lose_a_retired_one(bool retired)
    {
        var (body, source) = ReadStock(obstruction: false);
        var position = retired ? new Point3d(10, 5, 4) : new(10, 10, 8);
        var edge = Pick(body, position);
        var mass = new MassAttributeRecord(2, .5);
        var tagged = source with { Edges = source.Edges.SetItem(edge.Index, source.Edges[edge.Index] with { MassAttribute = mass }) };
        tagged.ValidateTopology(requireMatchingTrimParameters: true);
        var snapshot = JsonSerializer.Serialize(tagged);
        var accepted = BrepOperations.TryRoundSelectedEdges(tagged, Select(body, 2, reverse: false), out var rounded, out var faces);
        await Assert.That(JsonSerializer.Serialize(tagged)).IsEqualTo(snapshot);
        await Assert.That(accepted).IsEqualTo(!retired);
        if (retired)
        {
            await Assert.That(rounded).IsNull();
            await Assert.That(faces.IsEmpty).IsTrue();
            return;
        }
        if (rounded is null)
            throw new InvalidOperationException("The upper post edge retains its original mass attribute after clipping.");
        var retained = rounded.Edges[edge.Index];
        await Assert.That(retained.MassAttribute).IsEqualTo((MassAttributeRecord?)mass);
        await Assert.That((retained.Start, retained.End) != (tagged.Edges[edge.Index].Start, tagged.Edges[edge.Index].End)).IsTrue();
        await Assert.That(faces.Length).IsEqualTo(2);
    }

    private static (Brep Body, BrepRecord Record) ReadStock(bool obstruction)
    {
        static Brep Box(Vector3d origin, double x, double y, double z) =>
            BrepPrimitives.CreateBox(Frame3d.Identity.Translate(origin), x, y, z);

        var post = Brep.Boolean(Box(default, 50, 50, 4), Box(new(0, 0, 4), 10, 10, 30), BrepBooleanOperation.Union);
        var body = Brep.Boolean(post, Box(new(10, 10, -1), 5, 5, 6), BrepBooleanOperation.Difference);
        if (obstruction)
            body = Brep.Boolean(body, Box(new(10.5, 4, 4), 1, 2, 2), BrepBooleanOperation.Union);
        var record = BrepConverter.ToRecordWithRadialUses(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return (BrepConverter.ToKernel(record, validateTopology: true), record);
    }

    private static BrepEdgeRound[] Select(Brep body, double radius, bool reverse)
    {
        var alongY = new BrepEdgeRound(Pick(body, new(10, 5, 4)), radius);
        var alongX = new BrepEdgeRound(Pick(body, new(5, 10, 4)), radius);
        return reverse ? [alongX, alongY] : [alongY, alongX];
    }

    private static BrepVertexId FindVertex(Brep body, Point3d point) => Enumerable.Range(0, body.Vertices.Length)
        .Select(i => new BrepVertexId(i)).Single(id => body.GetVertex(id).Point == point);

    private static BrepEdgeId Pick(Brep body, Point3d point) => Enumerable.Range(0, body.Edges.Length)
        .Select(i => new BrepEdgeId(i)).Single(id => body.ClosestPointOnEdge(id, point) is
            { Distance: <= 1e-8, EdgeParameter: { } t } && body.GetEdge(id).Interval is var range && range.Min < t && t < range.Max);
}
