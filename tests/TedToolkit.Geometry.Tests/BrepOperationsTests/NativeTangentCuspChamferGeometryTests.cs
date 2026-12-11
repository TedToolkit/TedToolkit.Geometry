// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the rail geometry before sewing the selected chamfer on each hand of
// chamfer_chain_ending_at_single_branch_tangent_cusp_builds_both_hands.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeTangentCuspChamferGeometryTests
{
    private const double Tolerance = 1e-8;

    [Test]
    [Arguments(0d, false)]
    [Arguments(20d, true)]
    public async Task Should_fit_three_held_chamfer_rail_pairs_at_the_native_tangent_cusp(double yFace, bool reverse)
    {
        var (record, body) = Stock(yFace);
        var original = JsonSerializer.Serialize(record);
        var seed = Pick(body, new(16.25, yFace, 17.75));
        var selection = BrepOperations.FindTangentEdgeChain(record, [seed], double.DegreesToRadians(2)).Members.ToArray();
        await Assert.That(selection.Length).IsEqualTo(3);
        if (reverse)
            Array.Reverse(selection);
        await Assert.That(ExactRoundBuilder.TryPrepareTangentCuspChamferGeometry(body, selection, .4, Tolerance, out var prepared)).IsTrue();
        var geometry = prepared ?? throw new InvalidOperationException("The original crown side and two cylinders must admit the three rail pairs.");
        await Assert.That(new[] { geometry.Plane.Guide, geometry.Conic.Guide, geometry.Terminal.Guide }.ToHashSet().SetEquals(selection))
            .IsTrue();

        var atCusp = body.GetVertex(geometry.Cusp).Point;
        var cuspA = End(geometry.Terminal.First);
        var cuspB = End(geometry.Terminal.Second);
        await Assert.That(cuspA).IsEqualTo(atCusp);
        await Assert.That(cuspB).IsEqualTo(atCusp);
        var center = geometry.TerminalOffset.Curve;
        await Assert.That(center.Evaluate(center.DomainStart).X).IsEqualTo(19.6).Within(1e-12);
        var derivative = center.EvaluateJet(center.DomainStart, SplineKnotSide.Right).FirstDerivative;
        await Assert.That(Math.Abs(derivative.Y / derivative.Z)).IsEqualTo(Math.Sqrt(11d / 6)).Within(2e-5);
        await Assert.That(geometry.TerminalOffset.LiftDeviationBound).IsLessThan(Tolerance / 8);

        await Assert.That(End(geometry.Plane.First)).IsEqualTo(Start(geometry.Conic.First));
        await Assert.That(End(geometry.Plane.Second)).IsEqualTo(Start(geometry.Conic.Second));
        await Assert.That(End(geometry.Conic.First)).IsEqualTo(Start(geometry.Terminal.First));
        await Assert.That(End(geometry.Conic.Second)).IsEqualTo(Start(geometry.Terminal.Second));
        await Assert.That(End(geometry.Plane.First).Z).IsEqualTo(15.5 - .4 * Math.Sqrt(2)).Within(1e-12);
        await Assert.That(Start(geometry.Plane.First).X).IsEqualTo(14 - .4 * Math.Sqrt(2)).Within(1e-12);
        await Assert.That(Start(geometry.Plane.Second).Z).IsEqualTo(20d).Within(1e-12);
        await Assert.That(End(geometry.Conic.Second).Z).IsEqualTo(15 - 1 / Math.Sqrt(2)).Within(1e-12);

        foreach (var rail in new[] { geometry.Plane.First, geometry.Plane.Second, geometry.Conic.First, geometry.Conic.Second,
                     geometry.Terminal.First, geometry.Terminal.Second })
        {
            await Assert.That(rail.LiftGap).IsLessThanOrEqualTo(Tolerance);
            await Assert.That((rail.Parameters.DomainStart, rail.Parameters.DomainEnd)).IsEqualTo((rail.Curve.DomainStart, rail.Curve.DomainEnd));
            var owner = body.GetFace(rail.Owner);
            var domain = owner.ModeledDomain ?? owner.Surface.ActiveSurfaceBounds;
            await Assert.That(CurveGapQueries.TryBoundLiftGapInDomain(rail.Curve, rail.Parameters, owner.Surface, domain,
                new(rail.Curve.DomainStart, rail.Curve.DomainEnd), Tolerance, default, out _, usePolynomialPieces: true)).IsTrue();
        }

        await Assert.That(ExactRoundBuilder.TryPrepareTangentCuspChamferGeometry(body, selection, 1.1, Tolerance, out var oversized))
            .IsFalse();
        await Assert.That(oversized).IsNull();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body))).IsEqualTo(original);
        if (yFace == 20)
        {
            var shiftedRecord = ShiftAuthoredCuspUv(record, geometry.Terminal.Guide);
            var shifted = BrepConverter.ToKernel(shiftedRecord, validateTopology: true);
            await Assert.That(shifted.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            await Assert.That(shifted.CheckOutwardSolid().IsOutward).IsTrue();
            await Assert.That(shifted.TryBoundEdgeTrimGap(geometry.Terminal.Guide, Tolerance, out _)).IsTrue();
            await Assert.That(ExactRoundBuilder.TryPrepareTangentCuspChamferGeometry(shifted, selection, .4, Tolerance, out var unsupported))
                .IsFalse();
            await Assert.That(unsupported).IsNull();
        }

        static Point3d Start(ExactRoundBuilder.TangentCuspChamferRail rail) => rail.Curve.ControlPoints[0];
        static Point3d End(ExactRoundBuilder.TangentCuspChamferRail rail) => rail.Curve.ControlPoints[^1];
    }

    private static BrepRecord ShiftAuthoredCuspUv(BrepRecord record, BrepEdgeId guide)
    {
        var uses = record.Edges[guide.Index].Uses ??
            throw new InvalidOperationException("The original cusp rib must have authored radial uses.");
        var use = uses.Single(radial => radial.Face == 8);
        var loopId = record.Faces[use.Face].Loops[use.LoopIndex];
        var loop = record.Loops[loopId];
        var trim = loop.Trims[use.TrimIndex];
        if (trim.ParameterCurve is not SplineCurve2dRecord { Degree: 3 } uv || uv.Controls[0] is not { X: 18.5, Y: 0 })
            throw new InvalidOperationException("The transverse cylinder's authored trim must start at the original tangent station.");
        var start = uv.Controls[0];
        var moved = uv with { Controls = uv.Controls.SetItem(0, start with { X = start.X + 1e-11 }) };
        var replacement = loop with { Trims = loop.Trims.SetItem(use.TrimIndex, trim with { ParameterCurve = moved }) };
        var shifted = record with { Loops = record.Loops.SetItem(loopId, replacement) };
        shifted.ValidateTopology(requireMatchingTrimParameters: true);
        return shifted;
    }

    private static (BrepRecord Record, Brep Body) Stock(double y)
    {
        var stock = BrepPrimitives.CreateBox(Frame3d.Identity, 20, 20, 20);
        if (!BrepOperations.TryChamferOpenEdge(BrepConverter.ToRecordWithRadialUses(stock), Pick(stock, new(20, 10, 20)),
                6, out var bevel, out _, out _))
            throw new InvalidOperationException("The original D6 chamfer must build.");
        stock = BrepConverter.ToKernel(bevel, validateTopology: true);
        if (!ExactRoundBuilder.TryInsertOpenRound(stock, Pick(stock, new(20, y, 7)), 1.5, out var upright, out _, Tolerance))
            throw new InvalidOperationException("The original R1.5 cylinder must build.");
        (_, stock) = Exchange(upright);
        if (!ExactRoundBuilder.TryInsertOpenRound(stock, Pick(stock, new(20, 10, 14)), 1, out var round, out _, Tolerance))
            throw new InvalidOperationException("The ordinary transverse R1 must build its tangent rib.");
        return Exchange(round);
    }

    private static (BrepRecord Record, Brep Body) Exchange(Brep body)
    {
        var record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body))) ??
            throw new InvalidOperationException("The stock must survive portable readback.");
        BrepConverter.ValidateRecord(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return (record, BrepConverter.ToKernel(record, validateTopology: true));
    }

    private static BrepEdgeId Pick(Brep body, Point3d point) => body.ClosestEdgeTo(point)?.Edge ??
        throw new InvalidOperationException("The native stock edge must be selectable.");
}
