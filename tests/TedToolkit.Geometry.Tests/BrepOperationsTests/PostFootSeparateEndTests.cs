// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts post_foot_blends_stop_at_a_through_cut_corner in solidcore-ops/tests/blend.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class PostFootSeparateEndTests
{
    private const double Tolerance = 5e-7;

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_prepare_the_two_r2_sections_on_distinct_retained_opening_walls(bool reverse)
    {
        var stock = ReadStock(cutout: true);
        var before = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock));
        await Assert.That((stock.Faces.Length, stock.Edges.Length, stock.Vertices.Length, stock.Loops.Length))
            .IsEqualTo((13, 34, 22, 14));
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(stock.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(stock.GetVolume()).IsEqualTo(12900d).Within(1e-8);
        var alongY = new BrepEdgeRound(Pick(stock, new(10, 5, 4)), 2);
        var alongX = new BrepEdgeRound(Pick(stock, new(5, 10, 4)), 2);
        var (first, second) = reverse ? (alongX, alongY) : (alongY, alongX);
        var accepted = stock.TryPreparePostFootSeparateEnds(first, second, Tolerance, default, out var geometry);
        await Assert.That(accepted).IsTrue();
        if (geometry is null)
            throw new InvalidOperationException("The six-sector through opening must have two separate round ends.");

        await Assert.That(stock.GetVertex(geometry.Corner).Point).IsEqualTo(new Point3d(10, 10, 4));
        await Assert.That(geometry.PostCorner.Length).IsEqualTo(2);
        await Assert.That(stock.GetEdge(geometry.PostCorner[0]).Interval.Length > 0).IsTrue();
        var firstCornerEdge = stock.GetEdge(geometry.PostCorner[0]);
        var waypoint = stock.GetVertex((firstCornerEdge.StartVertex == geometry.Corner
            ? firstCornerEdge.EndVertex : firstCornerEdge.StartVertex)!.Value).Point;
        await Assert.That(waypoint).IsEqualTo(new Point3d(10, 10, 5));
        await Assert.That(geometry.First.OpeningWall != geometry.Second.OpeningWall).IsTrue();
        await Assert.That(geometry.First.Guide).IsEqualTo(first.Edge);
        await Assert.That(geometry.Second.Guide).IsEqualTo(second.Edge);
        await CheckEnd(geometry.First);
        await CheckEnd(geometry.Second);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock))).IsEqualTo(before);

        async Task CheckEnd(Brep.PostFootSeparateEnd end)
        {
            var isAlongY = end.Guide == alongY.Edge;
            var floorPoint = isAlongY ? new Point3d(12, 10, 4) : new Point3d(10, 12, 4);
            var diagonal = 2 * (1 - Math.Sqrt(.5));
            var diagonalPoint = isAlongY ? new Point3d(10 + diagonal, 10, 4 + diagonal)
                : new Point3d(10, 10 + diagonal, 4 + diagonal);
            await AssertNear(end.Patch.FirstRail.Start, floorPoint);
            await AssertNear(end.Patch.SecondRail.Start, new(10, 10, 6));
            await Assert.That(end.Patch.Cylinder.Radius).IsEqualTo(2d);
            await Assert.That(end.Patch.Centerline.Start.OffsetFrom(end.Patch.Centerline.End).Length)
                .IsEqualTo(10d).Within(Tolerance);
            await Assert.That(stock.GetFaceEdgeIds(end.Floor).Contains(end.OpeningRim)).IsTrue();
            await Assert.That(stock.GetFaceEdgeIds(end.OpeningWall).Contains(end.OpeningRim)).IsTrue();
            await Assert.That(stock.GetFaceEdgeIds(end.Wall).Contains(end.Guide)).IsTrue();
            var cap = stock.GetFace(end.OpeningWall);
            var plane = cap.Plane ?? throw new InvalidOperationException("The retained opening wall must keep its affine chart.");
            var coordinate = end.OpeningParameters.Evaluate(.5);
            var onCap = plane.Evaluate(coordinate.X, coordinate.Y);
            await AssertNear(onCap, diagonalPoint);
            var oldDomain = cap.ModeledDomain!.Value;
            await Assert.That(end.OpeningDomain.Contains(oldDomain.Min) && end.OpeningDomain.Contains(oldDomain.Max)).IsTrue();
            await Assert.That(end.OpeningDomain != oldDomain).IsTrue();
            var arc = end.Patch.Surface.CreateIsoCurveAtU(end.Patch.Surface.ActiveSurfaceBounds.U.Min);
            await Assert.That(arc.TryBoundLiftGap(end.OpeningParameters, plane.CreatePatch(end.OpeningDomain),
                out var gap, sufficientBound: Tolerance) && gap <= Tolerance).IsTrue();
        }
    }

    [Test]
    [Arguments(true, 6d)]
    [Arguments(false, 2d)]
    public async Task Should_decline_short_rims_or_a_post_without_the_opposite_opening(bool cutout, double radius)
    {
        var stock = ReadStock(cutout);
        var before = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock));
        var a = new BrepEdgeRound(Pick(stock, new(10, 5, 4)), radius);
        var b = new BrepEdgeRound(Pick(stock, new(5, 10, 4)), radius);
        await Assert.That(stock.TryPreparePostFootSeparateEnds(a, b, Tolerance, default, out var result)).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock))).IsEqualTo(before);
    }

    [Test]
    public async Task Should_refuse_a_nearly_square_but_sheared_through_opening()
    {
        var shear = new Transform3d(default, new(1, 0, 0), new(1e-9, 1, 0), new(0, 0, 1));
        var stock = ReadStock(cutout: true).Transform(shear);
        await Assert.That(stock.CheckOutwardSolid().IsOutward).IsTrue();
        var a = new BrepEdgeRound(Pick(stock, shear.Transform(new Point3d(10, 5, 4))), 2);
        var b = new BrepEdgeRound(Pick(stock, shear.Transform(new Point3d(5, 10, 4))), 2);
        await Assert.That(stock.TryPreparePostFootSeparateEnds(a, b, Tolerance, default, out var result)).IsFalse();
        await Assert.That(result).IsNull();
    }

    [Test]
    public async Task Should_require_both_original_trims_of_the_opening_rim()
    {
        var stock = ReadStock(cutout: true);
        var a = new BrepEdgeRound(Pick(stock, new(10, 5, 4)), 2);
        var b = new BrepEdgeRound(Pick(stock, new(5, 10, 4)), 2);
        var rim = Pick(stock, new(12.5, 10, 4));
        var use = stock.GetRadialEdgeUses(rim)[0];
        var loopId = stock.GetFace(use.Face).Loops[use.LoopIndex];
        var old = stock.GetLoop(loopId);
        var trims = Enumerable.Range(0, old.TrimCount).Select(old.GetTrim).ToArray();
        trims[use.TrimIndex] = trims[use.TrimIndex] with { ParameterCurve = null! };
        var loops = stock.Loops.ToArray();
        loops[loopId.Index] = new(trims);
        var altered = new Brep(stock.Vertices.ToArray(), stock.Edges.ToArray(), loops, stock.Faces.ToArray(),
            stock.Shells.ToArray(), stock.Regions.ToArray(), stock.Tolerance);

        await Assert.That(altered.TryPreparePostFootSeparateEnds(a, b, Tolerance, default, out var result)).IsFalse();
        await Assert.That(result).IsNull();
    }

    private static Brep ReadStock(bool cutout)
    {
        static Brep Box(Vector3d origin, double x, double y, double z) =>
            BrepPrimitives.CreateBox(Frame3d.Identity.Translate(origin), x, y, z);

        var plate = Box(default, 50, 50, 4);
        var post = Box(new(0, 0, 4), 10, 10, 30);
        var stock = Brep.Boolean(plate, post, BrepBooleanOperation.Union);
        if (cutout)
            stock = Brep.Boolean(stock, Box(new(10, 10, -1), 5, 5, 6), BrepBooleanOperation.Difference);
        var record = BrepConverter.ToRecordWithRadialUses(stock);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(record, validateTopology: true);
    }

    private static BrepEdgeId Pick(Brep body, Point3d point) => Enumerable.Range(0, body.Edges.Length)
        .Select(i => new BrepEdgeId(i)).Single(id => body.ClosestPointOnEdge(id, point) is
            { Distance: <= 1e-8, EdgeParameter: { } t } && body.GetEdge(id).Interval is var range && range.Min < t && t < range.Max);

    private static async Task AssertNear(Point3d a, Point3d b) =>
        await Assert.That(a.OffsetFrom(b).Length).IsLessThanOrEqualTo(Tolerance);
}
