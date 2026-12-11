// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the round from post_foot_blends_stop_at_a_through_cut_corner in solidcore-ops/tests/blend.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class PostFootSeparateEndAssemblyTests
{
    private const double Tolerance = 5e-7;

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_close_two_r2_rounds_on_the_original_through_opening(bool reverse)
    {
        var stock = ReadStock();
        var before = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock));
        var alongY = new BrepEdgeRound(Pick(stock, new(10, 5, 4)), 2);
        var alongX = new BrepEdgeRound(Pick(stock, new(5, 10, 4)), 2);
        var (first, second) = reverse ? (alongX, alongY) : (alongY, alongX);
        var accepted = stock.TryAssemblePostFootSeparateEnds(first, second, Tolerance, default, out var made, out var added);
        await Assert.That(accepted).IsTrue();
        if (made is null)
            throw new InvalidOperationException("Both supported cylindrical sectors must close in the same stock.");

        await Assert.That(added.SequenceEqual([new BrepFaceId(13), new BrepFaceId(14)])).IsTrue();
        await Assert.That((made.Faces.Length, made.Edges.Length, made.Vertices.Length, made.Loops.Length)).IsEqualTo((15, 40, 26, 16));
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock))).IsEqualTo(before);

        var bottom = Enumerable.Range(0, stock.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => stock.GetFace(id).Surface.ControlPoints.ToArray().All(point => point.Z == 0));
        var bottomFace = stock.GetFace(bottom);
        await Assert.That(made.GetFace(bottom)).IsSameReferenceAs(bottomFace);
        foreach (var loop in bottomFace.Loops.ToArray())
            await Assert.That(made.GetLoop(loop)).IsSameReferenceAs(stock.GetLoop(loop));

        await CheckClock(new(12.5, 10, 4), new(12, 10, 4));
        await CheckClock(new(10, 12.5, 4), new(10, 12, 4));
        await CheckClock(new(10, 10, 8), new(10, 10, 6));
        await CheckClock(new(15, 0, 4), new(12, 0, 4));
        await CheckClock(new(10, 0, 8), new(10, 0, 6));
        await CheckClock(new(0, 15, 4), new(0, 12, 4));
        await CheckClock(new(0, 10, 8), new(0, 10, 6));

        var lower = Pick(stock, new(10, 10, 2));
        var upper = Pick(stock, new(10, 10, 8));
        await Assert.That(made.GetEdge(lower)).IsEqualTo(stock.GetEdge(lower));
        var seam = Pick(made, new(10, 10, 5));
        await Assert.That(seam != lower && seam != upper).IsTrue();
        var foot = new Point3d(10, 10, 4);
        var footId = Enumerable.Range(0, stock.Vertices.Length).Select(i => new BrepVertexId(i))
            .Single(id => stock.GetVertex(id).Point == foot);
        await Assert.That(made.GetVertex(footId).Point).IsEqualTo(foot);
        var seamEdge = made.GetEdge(seam);
        await Assert.That(seamEdge.StartVertex == footId || seamEdge.EndVertex == footId).IsTrue();
        var junction = new Point3d(10, 10, 6);
        var oldOpeningWalls = stock.GetRadialEdgeUses(lower).ToArray().Select(use => use.Face).ToHashSet();
        await Assert.That(made.GetRadialEdgeUses(seam).ToArray().Select(use => use.Face).ToHashSet().SetEquals(oldOpeningWalls)).IsTrue();
        await Assert.That(made.TryBoundEdgeTrimGap(seam, Tolerance, out _)).IsTrue();
        await CheckArm(added[0], first.Edge == alongY.Edge);
        await CheckArm(added[1], second.Edge == alongY.Edge);

        var record = BrepConverter.ToRecordWithRadialUses(made);
        BrepConverter.ValidateRecord(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(record, validateTopology: true);
        var validation = result.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validation.IsValid).IsTrue().Because(string.Join(" | ", validation.Findings));
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(result.GetVolume(1e-9)).IsEqualTo(12980d - 20 * Math.PI).Within(2e-6);

        var diagonal = 2 * (1 - Math.Sqrt(.5));
        foreach (var along in new[] { true, false })
        {
            Point3d At(double offset) => along ? new(10 + offset, 9.5, 4 + offset) : new(9.5, 10 + offset, 4 + offset);
            await Assert.That(Inside(result, At(diagonal / 2))).IsTrue();
            await Assert.That(result.ClassifyPoint(At(diagonal)).Boundary?.Face).IsEqualTo((BrepFaceId?)(along != reverse ? added[0] : added[1]));
            await Assert.That(Inside(result, At(diagonal * 1.5))).IsFalse();
        }
        await Assert.That(Inside(result, new(10.25, 10.25, 2))).IsFalse();
        await Assert.That(Inside(result, new(10.25, 10.25, 4.25))).IsFalse();

        async Task CheckClock(Point3d probe, Point3d contact)
        {
            var id = Pick(stock, probe);
            var original = stock.GetEdge(id);
            var held = made.GetEdge(id);
            var station = stock.ClosestPointOnEdge(id, contact, 0)?.EdgeParameter ??
                throw new InvalidOperationException("The original edge clock must locate the certified contact.");
            var atStart = held.Interval.Min != original.Interval.Min;
            await Assert.That(held.Curve).IsSameReferenceAs(original.Curve);
            await Assert.That(held.Tolerance).IsEqualTo(original.Tolerance);
            await Assert.That(held.Interval).IsEqualTo(atStart ? new ParameterInterval(station, original.Interval.Max) :
                new ParameterInterval(original.Interval.Min, station));
            foreach (var use in stock.GetRadialEdgeUses(id).ToArray())
            {
                var retained = made.GetRadialEdgeUses(id).ToArray().Single(side => side.Face == use.Face);
                var prior = Trim(stock, use);
                var clipped = Trim(made, retained).ParameterCurve as BoundedUvCurve ??
                    throw new InvalidOperationException("The clipped trim must retain the caller's original UV basis.");
                await Assert.That(retained.IsUpper).IsEqualTo(use.IsUpper);
                await Assert.That(clipped.Source).IsSameReferenceAs(prior.ParameterCurve is BoundedUvCurve bounded ? bounded.Source : prior.ParameterCurve);
                await Assert.That((clipped.DomainStart, clipped.DomainEnd)).IsEqualTo((held.Interval.Min, held.Interval.Max));
            }
            await Assert.That(made.TryBoundEdgeTrimGap(id, Tolerance, out _)).IsTrue();
        }

        async Task CheckArm(BrepFaceId id, bool along)
        {
            var label = made.GetFace(id).SurfaceLabel as CylinderFaceLabel ??
                throw new InvalidOperationException("The returned face must be the selected exact cylinder.");
            await Assert.That(label.Radius).IsEqualTo(2d);
            await Assert.That(Math.Abs(along ? label.Frame.ZAxis.Y : label.Frame.ZAxis.X)).IsEqualTo(1d);
            var edges = made.GetFaceEdgeIds(id);
            await Assert.That(edges.Length).IsEqualTo(4);
            var nearFloor = along ? new Point3d(12, 10, 4) : new(10, 12, 4);
            var farFloor = along ? new Point3d(12, 0, 4) : new(0, 12, 4);
            var farWall = along ? new Point3d(10, 0, 6) : new(0, 10, 6);
            var rim = Pick(stock, along ? new(12.5, 10, 4) : new(10, 12.5, 4));
            var openingWall = stock.GetRadialEdgeUses(rim).ToArray().Single(use => oldOpeningWalls.Contains(use.Face)).Face;
            var farStop = Pick(stock, along ? new(15, 0, 4) : new(0, 15, 4));
            var farCap = stock.GetRadialEdgeUses(farStop).ToArray().Single(use =>
            {
                var plane = stock.GetFace(use.Face).Plane!;
                return Math.Abs(along ? plane.Normal.Y : plane.Normal.X) == 1;
            }).Face;
            await CheckArc(FindEdge(made, id, nearFloor, junction), openingWall);
            await CheckArc(FindEdge(made, id, farFloor, farWall), farCap);
            foreach (var edge in edges)
                await Assert.That(made.TryBoundEdgeTrimGap(edge, Tolerance, out _)).IsTrue();

            async Task CheckArc(BrepEdgeId edgeId, BrepFaceId owner)
            {
                var ownerUse = made.GetRadialEdgeUses(edgeId).ToArray().Single(use => use.Face != id);
                await Assert.That(ownerUse.Face).IsEqualTo(owner);
                await Assert.That(made.GetFace(owner).Plane).IsSameReferenceAs(stock.GetFace(owner).Plane);
                var arc = made.GetEdge(edgeId);
                var mid = arc.Curve.Evaluate(arc.Interval.Midpoint);
                var radius = mid.OffsetFrom(label.Frame.Origin).Cross(label.Frame.ZAxis).Length;
                await Assert.That(radius).IsEqualTo(2d).Within(1e-9);
            }
        }
    }

    private static bool Inside(Brep body, Point3d point) =>
        body.ClassifyPoint(point, includeBoundary: false).Region is { } region && !body.GetRegion(region).IsVoid;

    private static BrepTrim Trim(Brep body, BrepEdgeUseReference use) =>
        body.GetLoop(body.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);

    private static BrepEdgeId FindEdge(Brep body, BrepFaceId face, Point3d a, Point3d b) => body.GetFaceEdgeIds(face).Single(id =>
    {
        var edge = body.GetEdge(id);
        var start = body.GetVertex(edge.StartVertex!.Value).Point;
        var end = body.GetVertex(edge.EndVertex!.Value).Point;
        return start == a && end == b || start == b && end == a;
    });

    private static Brep ReadStock()
    {
        static Brep Box(Vector3d origin, double x, double y, double z) =>
            BrepPrimitives.CreateBox(Frame3d.Identity.Translate(origin), x, y, z);

        var post = Brep.Boolean(Box(default, 50, 50, 4), Box(new(0, 0, 4), 10, 10, 30), BrepBooleanOperation.Union);
        var stock = Brep.Boolean(post, Box(new(10, 10, -1), 5, 5, 6), BrepBooleanOperation.Difference);
        var record = BrepConverter.ToRecordWithRadialUses(stock);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(record, validateTopology: true);
    }

    private static BrepEdgeId Pick(Brep body, Point3d point) => Enumerable.Range(0, body.Edges.Length)
        .Select(i => new BrepEdgeId(i)).Single(id => body.ClosestPointOnEdge(id, point) is
            { Distance: <= 1e-8, EdgeParameter: { } t } && body.GetEdge(id).Interval is var range && range.Min < t && t < range.Max);
}
