// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the chamfer in post_foot_blends_keep_their_clearance_after_rotation.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class PostFootPlacedChamferTests
{
    private const double Tolerance = 5e-7;

    [Test]
    [Arguments(2d, false)]
    [Arguments(4.2d, true)]
    public async Task Should_publish_two_exact_planar_chamfers_on_the_original_rotated_post_foot(double setback, bool reverse)
    {
        var (input, source, rotation, a, b) = ReadStock(obstructed: false);
        var before = JsonSerializer.Serialize(input);
        var (first, second) = reverse ? (b, a) : (a, b);
        await CheckSolid(source);
        await Assert.That(source.TryPreparePostFootSeparateEnds(new(first, setback), new(second, setback), Tolerance,
            default, out var geometry)).IsTrue();
        if (geometry is null)
            throw new InvalidOperationException("The selected guides must keep the original floor, wall and cap roles.");
        await Assert.That(source.TryCertifyPostFootPlacedEndCorridor(geometry, Tolerance, default, out var corridor)).IsTrue();
        if (corridor is null)
            throw new InvalidOperationException("Both original terminal planes must keep their placed contact clocks.");

        await Assert.That(BrepOperations.TryBlendRunOut(input, [first, second], BrepBlendRunOutKind.Chamfer, [setback, setback],
            out var published, out var added)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
        if (published is null)
            throw new InvalidOperationException("The complete pair must publish atomically.");
        var exchanged = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(published)) ??
            throw new InvalidOperationException("The exact facets must survive portable exchange.");
        BrepConverter.ValidateRecord(exchanged);
        exchanged.ValidateTopology(requireMatchingTrimParameters: true);
        var chamfered = BrepConverter.ToKernel(exchanged, validateTopology: true);
        await CheckSolid(chamfered);
        await Assert.That((chamfered.Faces.Length, chamfered.Edges.Length, chamfered.Vertices.Length, chamfered.Loops.Length))
            .IsEqualTo((15, 40, 26, 16));
        await Assert.That(added.SequenceEqual([new BrepFaceId(source.Faces.Length), new BrepFaceId(source.Faces.Length + 1)])).IsTrue();
        var expected = 12900 + 10 * setback * setback;
        await Assert.That(Math.Abs(chamfered.GetVolume(1e-9) / expected - 1)).IsLessThan(1e-9);
        await CheckFacet(added[0], geometry.First, corridor.First.Face, first == a);
        await CheckFacet(added[1], geometry.Second, corridor.Second.Face, second == a);
        await Assert.That(IsMaterial(chamfered, rotation.Transform(new Point3d(11, 11, 2)))).IsFalse();
        var offset = setback / 8;
        foreach (var point in new[] { new Point3d(10 + offset, 5, 4 + offset), new(5, 10 + offset, 4 + offset) })
        {
            var placed = rotation.Transform(point);
            await Assert.That(IsMaterial(source, placed)).IsFalse();
            await Assert.That(IsMaterial(chamfered, placed)).IsTrue();
        }

        async Task CheckFacet(BrepFaceId id, Brep.PostFootSeparateEnd end, BrepFaceId far, bool alongY)
        {
            var face = chamfered.GetFace(id);
            var plane = face.Plane ?? throw new InvalidOperationException("An equal chamfer is an affine plane.");
            await Assert.That(face.SurfaceLabel).IsNull();
            await Assert.That(face.ModeledDomain).IsEqualTo(new Bounds2d(0, 0, 1, 1));
            var midpoint = alongY ? new Point3d(10 + setback / 2, 5, 4 + setback / 2) : new(5, 10 + setback / 2, 4 + setback / 2);
            await Assert.That(plane.Evaluate(.5, .5).OffsetFrom(rotation.Transform(midpoint)).Length).IsLessThan(1e-12);
            var expectedNormal = rotation.Transform(alongY ? new Vector3d(Math.Sqrt(.5), 0, Math.Sqrt(.5)) : new(0, Math.Sqrt(.5), Math.Sqrt(.5)));
            await Assert.That(Math.Abs(plane.Normal.Dot(expectedNormal))).IsEqualTo(1d).Within(1e-12);
            var edges = chamfered.GetFaceEdgeIds(id);
            await Assert.That(edges.Length).IsEqualTo(4);
            foreach (var edge in edges)
                await Assert.That(chamfered.TryBoundEdgeTrimGap(edge, Tolerance, out var gap) && gap <= Tolerance).IsTrue();
            foreach (var cap in new[] { end.OpeningWall, far })
            {
                var oldPlane = source.GetFace(cap).Plane ?? throw new InvalidOperationException("The original cap must be planar.");
                var keptPlane = chamfered.GetFace(cap).Plane ?? throw new InvalidOperationException("The result must keep the original cap plane.");
                await Assert.That((keptPlane.Origin, keptPlane.AxisU, keptPlane.AxisV)).IsEqualTo((oldPlane.Origin, oldPlane.AxisU, oldPlane.AxisV));
                var rib = edges.Intersect(chamfered.GetFaceEdgeIds(cap)).Single();
                await Assert.That(chamfered.GetEdge(rib).Curve is BSplineCurve { Degree: 1, ControlPoints.Length: 2 }).IsTrue();
            }
        }
    }

    [Test]
    public async Task Should_refuse_the_obstructed_rotated_chamfer_without_publishing_either_facet()
    {
        var (input, source, _, a, b) = ReadStock(obstructed: true);
        var before = JsonSerializer.Serialize(input);
        await CheckSolid(source);
        await Assert.That(source.TryPreparePostFootSeparateEnds(new(a, 4.2), new(b, 4.2), Tolerance, default, out var geometry)).IsTrue();
        if (geometry is null)
            throw new InvalidOperationException("The original obstacle must leave both selected rails intact.");
        await Assert.That(source.TryCertifyPostFootPlacedEndCorridor(geometry, Tolerance, default, out _)).IsFalse();
        await Assert.That(BrepOperations.TryBlendRunOut(input, [a, b], BrepBlendRunOutKind.Chamfer, [4.2, 4.2],
            out var refused, out var added)).IsFalse();
        await Assert.That(refused).IsNull();
        await Assert.That(added.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
    }

    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    public async Task Should_report_a_common_placed_chamfer_distance_only_when_the_exact_retry_builds(bool obstructed, bool reverse)
    {
        var (input, source, _, a, b) = ReadStock(obstructed);
        var before = JsonSerializer.Serialize(input);
        BrepEdgeId[] selection = reverse ? [b, a] : [a, b];
        await CheckSolid(source);
        await Assert.That(BrepOperations.TryBlendRunOutWithRefusal(input, selection, BrepBlendRunOutKind.Chamfer, [6d, 6d],
            out var declined, out var absent, out var refusal)).IsFalse();
        await Assert.That(declined).IsNull();
        await Assert.That(absent.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
        if (obstructed)
        {
            await Assert.That(refusal).IsNull();
            return;
        }
        var fit = refusal ?? throw new InvalidOperationException("The original rotated opening must report a proved common setback.");
        await Assert.That(fit.RetrySetback > 4.2 && fit.RetrySetback <= 5).IsTrue();
        var limiting = a.Index < b.Index ? a : b;
        var edge = source.GetEdge(limiting);
        var midpoint = edge.Curve.Evaluate(edge.Interval.Midpoint);
        await Assert.That(fit.Edge).IsEqualTo(limiting);
        await Assert.That(fit.EdgeMidpoint).IsEqualTo(new Coordinate3(midpoint.X, midpoint.Y, midpoint.Z));
        await Assert.That(BrepOperations.TryBlendRunOut(input, selection, BrepBlendRunOutKind.Chamfer, [fit.RetrySetback, fit.RetrySetback],
            out var published, out var added)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
        if (published is null)
            throw new InvalidOperationException("The exact returned distance must build on the identical record through the ordinary entry.");
        var exchanged = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(published)) ??
            throw new InvalidOperationException("The retried pair must survive strict portable exchange.");
        BrepConverter.ValidateRecord(exchanged);
        exchanged.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(exchanged, validateTopology: true);
        await CheckSolid(body);
        await Assert.That(added.SequenceEqual([new BrepFaceId(source.Faces.Length), new BrepFaceId(source.Faces.Length + 1)])).IsTrue();
        await Assert.That(added.All(id => body.GetFace(id) is { Plane: not null, SurfaceLabel: null })).IsTrue();
        var expected = 12900 + 10 * fit.RetrySetback * fit.RetrySetback;
        await Assert.That(Math.Abs(body.GetVolume(1e-9) / expected - 1)).IsLessThan(1e-9);
    }

    [Test]
    public async Task Should_keep_the_native_distant_bore_and_refuse_a_bore_crossing_the_placed_chamfers()
    {
        const double width = 4.2;
        var (input, source, rotation, a, b) = ReadStock(obstructed: false, bore: (new(34, 30, -1), 1.5));
        var snapshot = JsonSerializer.Serialize(input);
        await CheckSolid(source);
        await Assert.That(BrepOperations.TryBlendRunOut(input, [b, a], BrepBlendRunOutKind.Chamfer, [width, width],
            out var published, out var added)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
        if (published is null)
            throw new InvalidOperationException("The native distant bore must leave room for both placed chamfers.");
        var exchanged = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(published)) ??
            throw new InvalidOperationException("The original bore charts and new facets must survive portable exchange.");
        BrepConverter.ValidateRecord(exchanged);
        exchanged.ValidateTopology(requireMatchingTrimParameters: true);
        var chamfered = BrepConverter.ToKernel(exchanged, validateTopology: true);
        await CheckSolid(chamfered);
        await Assert.That((chamfered.Faces.Length, chamfered.Edges.Length, chamfered.Vertices.Length, chamfered.Loops.Length))
            .IsEqualTo((16, 43, 28, 19));
        await Assert.That(added.SequenceEqual([new BrepFaceId(source.Faces.Length), new BrepFaceId(source.Faces.Length + 1)])).IsTrue();
        await Assert.That(added.All(id => chamfered.GetFace(id) is { Plane: not null, SurfaceLabel: null })).IsTrue();
        var expected = 12900 - 9 * Math.PI + 20 * .5 * width * width;
        await Assert.That(Math.Abs(chamfered.GetVolume(1e-9) / expected - 1)).IsLessThan(1e-9);
        var offset = width / 8;
        foreach (var (point, inside) in new (Point3d, bool)[]
        {
            (new(34, 30, 2), false), (new(37, 30, 2), true),
            (new(10 + offset, 5, 4 + offset), true), (new(5, 10 + offset, 4 + offset), true),
        })
            await Assert.That(IsMaterial(chamfered, rotation.Transform(point))).IsEqualTo(inside);

        var cylinder = Enumerable.Range(0, source.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => source.GetFace(id).SurfaceLabel is CylinderFaceLabel { Radius: 1.5 });
        await Assert.That(JsonSerializer.Serialize(exchanged.Faces[cylinder.Index]))
            .IsEqualTo(JsonSerializer.Serialize(input.Faces[cylinder.Index]));
        var rims = source.GetFaceEdgeIds(cylinder);
        await Assert.That(rims.Length).IsEqualTo(3);
        foreach (var id in rims)
        {
            await Assert.That(JsonSerializer.Serialize(exchanged.Edges[id.Index])).IsEqualTo(JsonSerializer.Serialize(input.Edges[id.Index]));
            await Assert.That(chamfered.TryBoundEdgeTrimGap(id, Tolerance, out var gap) && gap <= Tolerance).IsTrue();
            foreach (var use in input.Edges[id.Index].Uses ?? throw new InvalidOperationException("The bore must retain its original radial uses."))
            {
                var originalLoop = input.Faces[use.Face].Loops[use.LoopIndex];
                var keptLoop = exchanged.Faces[use.Face].Loops[use.LoopIndex];
                await Assert.That(keptLoop).IsEqualTo(originalLoop);
                await Assert.That(JsonSerializer.Serialize(exchanged.Loops[keptLoop]))
                    .IsEqualTo(JsonSerializer.Serialize(input.Loops[originalLoop]));
            }
        }

        // The moved hole intersects material added by the actual clear operation.
        await Assert.That(IsMaterial(chamfered, rotation.Transform(new Point3d(10.8, 5, 4.2)))).IsTrue();
        var (blocked, obstructed, _, first, second) = ReadStock(obstructed: false, bore: (new(10.8, 5, -1), .5));
        var blockedSnapshot = JsonSerializer.Serialize(blocked);
        await CheckSolid(obstructed);
        await Assert.That(IsMaterial(obstructed, rotation.Transform(new Point3d(10.8, 5, 2)))).IsFalse();
        await Assert.That(BrepOperations.TryBlendRunOut(blocked, [first, second], BrepBlendRunOutKind.Chamfer, [width, width],
            out var declined, out var absent)).IsFalse();
        await Assert.That(declined).IsNull();
        await Assert.That(absent.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(blocked)).IsEqualTo(blockedSnapshot);
    }

    private static (BrepRecord Record, Brep Body, Transform3d Rotation, BrepEdgeId AlongY, BrepEdgeId AlongX) ReadStock(
        bool obstructed, (Vector3d Origin, double Radius)? bore = null)
    {
        var post = Brep.Boolean(Box(default, 50, 50, 4), Box(new(0, 0, 4), 10, 10, 30), BrepBooleanOperation.Union);
        var raw = Brep.Boolean(post, Box(new(10, 10, -1), 5, 5, 6), BrepBooleanOperation.Difference);
        if (obstructed)
            raw = Brep.Boolean(raw, Box(new(10.5, 4, 4), 1, 2, 2), BrepBooleanOperation.Union);
        if (bore is { } drill)
            raw = Brep.Boolean(raw, BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(drill.Origin), drill.Radius, 6),
                BrepBooleanOperation.Difference);
        var rotation = Transform3d.CreateAxisRotation(default, new(0, 0, 1), Math.PI / 6);
        var record = BrepConverter.ToRecordWithRadialUses(raw.Transform(rotation));
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        return (record, body, rotation, Pick(new(10, 5, 4)), Pick(new(5, 10, 4)));

        BrepEdgeId Pick(Point3d point) => body.ClosestEdgeTo(rotation.Transform(point))?.Edge ??
            throw new InvalidOperationException("The original placed guide must remain selectable.");

        static Brep Box(Vector3d origin, double x, double y, double z) => BrepPrimitives.CreateBox(Frame3d.Identity.Translate(origin), x, y, z);
    }

    private static async Task CheckSolid(Brep body)
    {
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
    }

    private static bool IsMaterial(Brep body, Point3d point) => body.ClassifyPoint(point, includeBoundary: false).Region is { } id
        ? !body.GetRegion(id).IsVoid : throw new InvalidOperationException("The native test point must classify away from the boundary.");
}
