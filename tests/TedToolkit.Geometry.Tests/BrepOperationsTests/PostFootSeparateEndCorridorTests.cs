// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the square post-foot support and obstruction in solidcore-ops/tests/blend.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class PostFootSeparateEndCorridorTests
{
    private const double Tolerance = 5e-7;

    [Test]
    [Arguments("clear", false)]
    [Arguments("clear", true)]
    [Arguments("wide-clear", false)]
    [Arguments("distant", false)]
    [Arguments("obstructed", false)]
    [Arguments("translated-clear", false)]
    [Arguments("translated-boundary", false)]
    public async Task Should_hold_the_original_caps_and_detect_an_obstacle_between_the_rails(string obstacle, bool reverse)
    {
        var translated = obstacle is "translated-clear" or "translated-boundary";
        var offset = translated ? 90d : 0d;
        var radius = obstacle is "clear" or "distant" ? 2d : 4.2d;
        var stock = ReadStock(obstacle, offset, radius);
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(stock.CheckOutwardSolid().IsOutward).IsTrue();
        var before = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock));
        var alongY = new BrepEdgeRound(Pick(stock, new(10 + offset, 5, 4)), radius);
        var alongX = new BrepEdgeRound(Pick(stock, new(5 + offset, 10, 4)), radius);
        var (first, second) = reverse ? (alongX, alongY) : (alongY, alongX);
        var prepared = stock.TryPreparePostFootSeparateEnds(first, second, Tolerance, default, out var geometry);
        await Assert.That(prepared).IsTrue();
        if (geometry is null)
            throw new InvalidOperationException("The obstacle control preserves both rails and near owner roles.");

        if (radius == 4.2d)
        {
            var floorContact = geometry.First.Patch.FirstRail.Start.Z;
            await Assert.That(floorContact).IsLessThan(4d);
            await Assert.That(floorContact).IsEqualTo(4d).Within(1e-14);
        }
        if (obstacle == "translated-boundary")
        {
            var edgeX = 100d + radius;
            var railX = geometry.First.Patch.FirstRail.Start.X;
            await Assert.That((stock.Faces.Length, stock.Edges.Length, stock.Vertices.Length)).IsEqualTo((19, 46, 30));
            await Assert.That(railX).IsEqualTo(edgeX);
            await Assert.That(railX - 100d).IsGreaterThan(radius);
            await Assert.That(stock.Faces.ToArray().Any(face => face.Plane is { } plane &&
                Math.Abs(plane.Normal.X) == 1 && plane.Origin.X == edgeX)).IsTrue();
        }

        var accepted = stock.TryCertifyPostFootEndCorridor(geometry, Tolerance, default, out var corridor);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock))).IsEqualTo(before);
        if (obstacle is "obstructed" or "translated-boundary")
        {
            await Assert.That(accepted).IsFalse();
            await Assert.That(corridor).IsNull();
            return;
        }
        await Assert.That(accepted).IsTrue();
        if (corridor is null)
            throw new InvalidOperationException("A clear arm must retain an exact original far cap.");
        await Assert.That(corridor.First.Face != corridor.Second.Face).IsTrue();
        await VerifyFarCap(geometry.First, corridor.First);
        await VerifyFarCap(geometry.Second, corridor.Second);

        async Task VerifyFarCap(Brep.PostFootSeparateEnd end, Brep.PostFootFarCap cap)
        {
            var face = stock.GetFace(cap.Face);
            var plane = face.Plane ?? throw new InvalidOperationException("The source cap must have an affine chart.");
            var normal = end.Guide == alongY.Edge ? new Vector3d(0, 1, 0) : new(1, 0, 0);
            await Assert.That(Math.Abs(normal.Dot(plane.Normal))).IsEqualTo(1d);
            await Assert.That(normal.Dot(plane.Origin.OffsetFrom(default))).IsEqualTo(normal.X * offset);
            await VerifyContact(cap.FloorStop, cap.FloorStation, end.Patch.FirstRail.End, end.Floor);
            await VerifyContact(cap.WallStop, cap.WallStation, end.Patch.SecondRail.End, end.Wall);
            await Assert.That(stock.GetFaceEdgeIds(cap.Face).Contains(cap.FloorStop)).IsTrue();
            await Assert.That(stock.GetFaceEdgeIds(cap.Face).Contains(cap.WallStop)).IsTrue();

            var chart = end.Patch.Surface;
            var curve = chart.CreateIsoCurveAtU(chart.ActiveSurfaceBounds.U.Max);
            await Assert.That((curve.DomainStart, curve.DomainEnd)).IsEqualTo((cap.Parameters.DomainStart, cap.Parameters.DomainEnd));
            await Assert.That(curve.TryBoundLiftGap(cap.Parameters, plane.CreatePatch(cap.Domain), out var bound,
                sufficientBound: Tolerance) && bound <= Tolerance).IsTrue();
            var uv = cap.Parameters.Evaluate(.5);
            await Assert.That(plane.Evaluate(uv.X, uv.Y).OffsetFrom(curve.Evaluate(.5)).Length)
                .IsLessThanOrEqualTo(Tolerance);
        }

        async Task VerifyContact(BrepEdgeId id, double station, Point3d expected, BrepFaceId owner)
        {
            var edge = stock.GetEdge(id);
            await Assert.That(edge.Interval.Min < station && station < edge.Interval.Max).IsTrue();
            await Assert.That(edge.Curve.Evaluate(station).OffsetFrom(expected).Length).IsLessThanOrEqualTo(Tolerance);
            await Assert.That(stock.GetFaceEdgeIds(owner).Contains(id)).IsTrue();
        }
    }

    private static Brep ReadStock(string obstacle, double offset, double radius)
    {
        static Brep Box(Vector3d origin, double x, double y, double z) =>
            BrepPrimitives.CreateBox(Frame3d.Identity.Translate(origin), x, y, z);

        var post = Brep.Boolean(Box(new(offset, 0, 0), 50, 50, 4), Box(new(offset, 0, 4), 10, 10, 30), BrepBooleanOperation.Union);
        var stock = Brep.Boolean(post, Box(new(offset + 10, 10, -1), 5, 5, 6), BrepBooleanOperation.Difference);
        if (obstacle == "translated-boundary")
            stock = Brep.Boolean(stock, Box(new(100d + radius, 4, 4.25), 1, 2, 1), BrepBooleanOperation.Union);
        else if (obstacle is "obstructed" or "distant")
        {
            var origin = obstacle == "obstructed" ? new Vector3d(10.5, 4, 4) : new(35, 35, 4);
            stock = Brep.Boolean(stock, Box(origin, 1, 2, 2), BrepBooleanOperation.Union);
        }
        var record = BrepConverter.ToRecordWithRadialUses(stock);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(record, validateTopology: true);
    }

    private static BrepEdgeId Pick(Brep body, Point3d point) => Enumerable.Range(0, body.Edges.Length)
        .Select(i => new BrepEdgeId(i)).Single(id => body.ClosestPointOnEdge(id, point) is
            { Distance: <= 1e-8, EdgeParameter: { } t } && body.GetEdge(id).Interval is var range && range.Min < t && t < range.Max);
}
