// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the original common corner in blend.rs::post_foot_blends_keep_the_mitre_without_a_through_cut.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class PostFootMitreGeometryTests
{
    private const double Tolerance = 5e-7;

    [Test]
    [Arguments(true, false, false)]
    [Arguments(true, true, false)]
    [Arguments(false, false, false)]
    [Arguments(false, true, false)]
    [Arguments(true, false, true)]
    [Arguments(false, true, true)]
    public async Task Should_prepare_the_native_common_mitre_in_both_original_arm_clocks(bool round, bool reverse, bool translate)
    {
        var shift = translate ? new Vector3d(80, -30, 16) : default;
        var (input, stock) = ReadStock(shift);
        Point3d Point(double x, double y, double z) => new(x + shift.X, y + shift.Y, z + shift.Z);
        var snapshot = JsonSerializer.Serialize(input);
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(stock.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(stock.GetVolume(1e-9)).IsEqualTo(13000d).Within(3e-9);

        var a = new BrepEdgeRound(Pick(stock, Point(10, 5, 4)), 1);
        var b = new BrepEdgeRound(Pick(stock, Point(5, 10, 4)), 1);
        var first = reverse ? b : a;
        var second = reverse ? a : b;
        var kind = round ? BrepBlendRunOutKind.Round : BrepBlendRunOutKind.Chamfer;
        if (!stock.TryPreparePostFootMitre(first, second, kind, Tolerance, default, out var proof))
            throw new InvalidOperationException("The original two support strips must share one proved mitre.");
        await Assert.That((proof.First.Guide, proof.Second.Guide)).IsEqualTo((first.Edge, second.Edge));
        await Assert.That(proof.Upright).IsEqualTo(Pick(stock, Point(10, 10, 10)));
        await Assert.That(stock.GetVertex(proof.Corner).Point).IsEqualTo(Point(10, 10, 4));
        var held = stock.GetEdge(proof.Upright);
        await Assert.That(held.Interval.Min < proof.UprightStation && proof.UprightStation < held.Interval.Max).IsTrue();
        await Assert.That(held.Curve.Evaluate(proof.UprightStation).OffsetFrom(Point(10, 10, 5)).Length).IsLessThan(1e-12);
        await Assert.That(proof.Seam.Evaluate(0)).IsEqualTo(Point(11, 11, 4));
        await Assert.That(proof.Seam.Evaluate(1)).IsEqualTo(Point(10, 10, 5));
        await Assert.That(proof.Seam.Degree).IsEqualTo(round ? 2 : 1);
        var expectedMid = round ? Point(11 - Math.Sqrt(.5), 11 - Math.Sqrt(.5), 5 - Math.Sqrt(.5)) : Point(10.5, 10.5, 4.5);
        await Assert.That(proof.Seam.Evaluate(.5).OffsetFrom(expectedMid).Length).IsLessThan(1e-12);

        foreach (var arm in new[] { proof.First, proof.Second })
        {
            var original = stock.GetFace(arm.Far.Face);
            await Assert.That(original.Plane).IsNotNull();
            await Assert.That((Bounds2d?)arm.Far.Domain).IsEqualTo(original.ModeledDomain);
            await Assert.That(arm.SeamParameters.Degree).IsEqualTo(round ? 3 : 1);
            await Assert.That(round ? arm.Cylinder is { Radius: 1 } && arm.Facet is null :
                arm.Cylinder is null && arm.Facet is not null).IsTrue();
            await Assert.That(arm.SeamParameters.ControlPoints.ToArray().All(p =>
                arm.Surface.ActiveSurfaceBounds.Contains(new Point2d(p.X, p.Y)))).IsTrue();
            await Assert.That(proof.Seam.TryBoundLiftGap(arm.SeamParameters, arm.Surface, out var lift,
                resolution: Tolerance / 16, sufficientBound: Tolerance) && lift <= Tolerance).IsTrue();
            var cap = arm.Surface.CreateIsoCurveAtU(arm.Surface.ActiveSurfaceBounds.U.Max);
            await Assert.That(arm.Far.Parameters.ControlPoints.ToArray().All(p => arm.Far.Domain.Contains(new Point2d(p.X, p.Y)))).IsTrue();
            await Assert.That(cap.TryBoundLiftGap(arm.Far.Parameters, original.Surface, out var capLift,
                resolution: Tolerance / 16, sufficientBound: Tolerance) && capLift <= Tolerance).IsTrue();
            await Assert.That(stock.GetEdge(arm.Far.FloorStop).Curve.Evaluate(arm.Far.FloorStation)
                .OffsetFrom(cap.Evaluate(cap.DomainStart)).Length).IsLessThan(1e-12);
            await Assert.That(stock.GetEdge(arm.Far.WallStop).Curve.Evaluate(arm.Far.WallStation)
                .OffsetFrom(cap.Evaluate(cap.DomainEnd)).Length).IsLessThan(1e-12);
            await Assert.That(stock.TryBoundEdgeTrimGap(arm.Guide, Tolerance, out _)).IsTrue();
            await Assert.That(stock.TryBoundEdgeTrimGap(arm.Far.FloorStop, Tolerance, out _)).IsTrue();
            await Assert.That(stock.TryBoundEdgeTrimGap(arm.Far.WallStop, Tolerance, out _)).IsTrue();
        }
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock))).IsEqualTo(snapshot);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_require_the_original_three_sector_corner_and_an_equal_size(bool throughCut)
    {
        var (input, stock) = ReadStock(default, throughCut);
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(stock.CheckOutwardSolid().IsOutward).IsTrue();
        var snapshot = JsonSerializer.Serialize(input);
        var a = new BrepEdgeRound(Pick(stock, new(10, 5, 4)), 1);
        var b = new BrepEdgeRound(Pick(stock, new(5, 10, 4)), throughCut ? 1 : 2);
        foreach (var kind in new[] { BrepBlendRunOutKind.Round, BrepBlendRunOutKind.Chamfer })
        {
            await Assert.That(stock.TryPreparePostFootMitre(a, b, kind, Tolerance, default, out var proof)).IsFalse();
            await Assert.That(proof).IsNull();
        }
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock))).IsEqualTo(snapshot);
    }

    private static (BrepRecord Record, Brep Stock) ReadStock(Vector3d shift, bool throughCut = false)
    {
        Brep Box(Vector3d position, double x, double y, double z) =>
            BrepPrimitives.CreateBox(Frame3d.Identity.Translate(position.Add(shift)), x, y, z);
        var stock = Brep.Boolean(Box(default, 50, 50, 4), Box(new(0, 0, 4), 10, 10, 30), BrepBooleanOperation.Union);
        if (throughCut)
            stock = Brep.Boolean(stock, Box(new(10, 10, -1), 5, 5, 6), BrepBooleanOperation.Difference);
        var record = BrepConverter.ToRecordWithRadialUses(stock);
        BrepConverter.ValidateRecord(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return (record, BrepConverter.ToKernel(record, validateTopology: true));
    }

    private static BrepEdgeId Pick(Brep body, Point3d point) => body.ClosestEdgeTo(point)?.Edge ??
        throw new InvalidOperationException("Expected the original post edge.");
}
