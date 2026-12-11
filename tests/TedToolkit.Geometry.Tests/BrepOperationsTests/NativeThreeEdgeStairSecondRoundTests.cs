// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-ops/tests/blend.rs::a_stair_rounded_convex_first_rolls_its_concave_chain_over_the_round.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeThreeEdgeStairSecondRoundTests
{
    private const double Tolerance = 1e-8;
    private const double NativeVolume = 3000.047071660769;

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_roll_the_concave_chain_through_the_retained_convex_cylinder(bool reverse)
    {
        var stock = ReadRolledOnce();
        var record = BrepConverter.ToRecordWithRadialUses(stock);
        var before = JsonSerializer.Serialize(record);
        var line = Pick(stock, new(5, 0, 0));
        var s = Math.Sqrt(.5);
        var rib = Pick(stock, new(1 - s, 0, -1 + s));
        var rounds = reverse ? new BrepEdgeRound[] { new(rib, 1), new(line, 1) } : [new(line, 1), new(rib, 1)];
        var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(record, rounds, out var result, out var added, out var refusal);
        await Assert.That(accepted).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(before);
        if (result is null)
            throw new InvalidOperationException("The ordinary selected concave chain must return its closed stock.");

        BrepConverter.ValidateRecord(result);
        result.ValidateTopology(requireMatchingTrimParameters: true);
        var read = BrepConverter.ToKernel(result, validateTopology: true);
        await Assert.That((read.Faces.Length, read.Edges.Length, read.Vertices.Length, read.Loops.Length)).IsEqualTo((11, 26, 17, 11));
        await Assert.That(read.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(read.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(read.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(added.Length).IsEqualTo(2);
        await Assert.That(read.GetVolume(1e-12)).IsEqualTo(NativeVolume).Within(NativeVolume * 1e-11);

        var torus = added[0];
        var cylinder = added[1];
        await Assert.That(torus).IsEqualTo(new BrepFaceId(stock.Faces.Length));
        await Assert.That(cylinder).IsEqualTo(new BrepFaceId(stock.Faces.Length + 1));
        await Assert.That(read.Faces.ToArray().Count(face => face.SurfaceLabel is TorusFaceLabel)).IsEqualTo(1);
        await Assert.That(read.GetFace(cylinder).SurfaceLabel is CylinderFaceLabel { Radius: 1 }).IsTrue();
        var label = (TorusFaceLabel)read.GetFace(torus).SurfaceLabel!;
        await Assert.That((label.MajorRadius, label.MinorRadius)).IsEqualTo((2d, 1d));
        await Assert.That(label.Frame.Origin).IsEqualTo(new Point3d(1, -1, -1));
        await Assert.That(label.Frame.ZAxis).IsEqualTo(new Vector3d(0, -1, 0));

        var convex = stock.GetRadialEdgeUses(rib).ToArray().Select(use => use.Face)
            .Single(id => stock.GetFace(id).SurfaceLabel is CylinderFaceLabel);
        var front = stock.GetRadialEdgeUses(rib).ToArray().Select(use => use.Face).Single(id => id != convex);
        var seam = Pick(stock, new(0, 0, 5));
        var cliff = stock.GetRadialEdgeUses(seam).ToArray().Select(use => use.Face).Single(id => id != front);
        await CheckPlane(front);
        await CheckPlane(cliff);
        var retainedBand = read.GetFace(convex).Surface.CoverCoincidentSurface(stock.GetFace(convex).Surface,
            Tolerance / 8, allowWrappedSeams: false);
        await Assert.That(retainedBand.Status).IsEqualTo(CoincidentSurfaceCoverStatus.Covered);
        await Assert.That(read.GetFace(convex).ModeledDomain).IsEqualTo(stock.GetFace(convex).ModeledDomain);

        await Assert.That(read.GetFaceEdgeIds(torus).Count()).IsEqualTo(4);
        var q = new Point3d(0, -1, -1);
        var crest = new Point3d(0, 0, Math.Sqrt(3) - 1);
        var pivot = new Point3d(1, -1, 0);
        var d = new Point3d(1, 0, 1);
        await CheckTorusEdge(cliff, q, crest, isCrease: true);
        await CheckTorusEdge(front, d, crest, isCrease: false);
        await CheckTorusEdge(convex, pivot, q, isCrease: false);
        await CheckTorusEdge(cylinder, pivot, d, isCrease: false);

        await CheckClock(Pick(stock, new(1, -5, 0)), 1, 10);
        await CheckClock(Pick(stock, new(0, -5, -1)), 1, 10);
        await CheckClock(seam, crest.Z / 10, 1);
        await CheckClock(Pick(stock, new(10, -5, 0)), 0, .45);
        await CheckClock(Pick(stock, new(10, 0, 5)), 0, .9);
        var beforeMaterial = new Point3d(.6745252467817889, -.2575378797541251, .21468831559130627);
        var stillVoid = new Point3d(.6562239765925669, -.32824855787277984, .28298958578052824);
        await Assert.That(IsMaterial(stock, beforeMaterial)).IsFalse();
        await Assert.That(IsMaterial(read, beforeMaterial)).IsTrue();
        await Assert.That(IsMaterial(read, stillVoid)).IsFalse();
        await Assert.That(IsMaterial(read, new(.1, -5, -.1))).IsFalse();
        await Assert.That(IsMaterial(read, new(.1, .5, -.1))).IsTrue();

        async Task CheckPlane(BrepFaceId id)
        {
            var previous = stock.GetFace(id).Plane ?? throw new InvalidOperationException("The stock owner must be affine.");
            var current = read.GetFace(id).Plane ?? throw new InvalidOperationException("The held owner must be affine.");
            await Assert.That((current.Origin, current.AxisU, current.AxisV)).IsEqualTo((previous.Origin, previous.AxisU, previous.AxisV));
            await Assert.That(read.GetFace(id).ModeledDomain).IsEqualTo(stock.GetFace(id).ModeledDomain);
        }

        async Task CheckClock(BrepEdgeId id, double min, double max)
        {
            var previous = stock.GetEdge(id);
            var current = read.GetEdge(id);
            await Assert.That(current.Interval.Min).IsEqualTo(min).Within(1e-12);
            await Assert.That(current.Interval.Max).IsEqualTo(max).Within(1e-12);
            await Assert.That(read.TryBoundEdgeTrimGap(id, Tolerance, out _)).IsTrue();
            foreach (var oldUse in stock.GetRadialEdgeUses(id).ToArray())
            {
                var use = read.GetRadialEdgeUses(id).ToArray().Single(item => item.Face == oldUse.Face);
                await Assert.That(use.IsUpper).IsEqualTo(oldUse.IsUpper);
                var formerUv = Trim(stock, oldUse).ParameterCurve;
                var heldUv = Trim(read, use).ParameterCurve;
                await Assert.That((heldUv.DomainStart, heldUv.DomainEnd)).IsEqualTo((current.Interval.Min, current.Interval.Max));
                foreach (var fraction in new[] { 0d, .5, 1d })
                {
                    var t = current.Interval.Evaluate(fraction);
                    await Assert.That(current.Curve.Evaluate(t).OffsetFrom(previous.Curve.Evaluate(t)).Length).IsLessThan(1e-12);
                    await Assert.That(heldUv.Evaluate(t).OffsetFrom(formerUv.Evaluate(t)).Length).IsLessThan(1e-12);
                }
            }
        }

        async Task CheckTorusEdge(BrepFaceId beside, Point3d from, Point3d to, bool isCrease)
        {
            var id = read.GetFaceEdgeIds(torus).Single(edge => read.GetRadialEdgeUses(edge).ToArray().Any(use => use.Face == beside));
            var edge = read.GetEdge(id);
            var start = read.GetVertex(edge.StartVertex!.Value).Point;
            var end = read.GetVertex(edge.EndVertex!.Value).Point;
            await Assert.That(Math.Min(start.OffsetFrom(from).Length + end.OffsetFrom(to).Length,
                start.OffsetFrom(to).Length + end.OffsetFrom(from).Length)).IsLessThan(1e-12);
            await Assert.That(read.TryBoundEdgeTrimGap(id, Tolerance, out _)).IsTrue();
            var torusUse = read.GetRadialEdgeUses(id).ToArray().Single(use => use.Face == torus);
            var besideUse = read.GetRadialEdgeUses(id).ToArray().Single(use => use.Face == beside);
            var form = read.GetFace(torus).Surface;
            var exterior = read.Shells.ToArray().Single(shell => read.GetRegion(shell.Region).IsExterior);
            for (var i = 1; i < 8; i++)
            {
                var t = edge.Interval.Evaluate(i / 8d);
                var uv = Trim(read, torusUse).ParameterCurve.Evaluate(t);
                var normal = OutwardNormal(torus, torusUse, t);
                var p = form.Evaluate(uv.X, uv.Y);
                var rho = double.Hypot(p.X - 1, p.Z + 1);
                var center = new Point3d(1, -1, -1).Along(new(p.X - 1, 0, p.Z + 1), 2 / rho);
                var exact = center.OffsetFrom(p);
                exact = exact.Scale(1 / exact.Length);
                await Assert.That(normal.Subtract(exact).Length).IsLessThan(1e-9);
                if (isCrease)
                    await Assert.That(Math.Abs(normal.X)).IsEqualTo((2 - rho) / rho).Within(1e-9);
                else
                    await Assert.That(normal.Subtract(OutwardNormal(beside, besideUse, t)).Length).IsLessThan(1e-9);
            }

            Vector3d OutwardNormal(BrepFaceId face, BrepEdgeUseReference use, double t)
            {
                var uv = Trim(read, use).ParameterCurve.Evaluate(t);
                if (!read.GetFace(face).Surface.TryEvaluateNormal(uv.X, uv.Y, out var normal))
                    throw new InvalidOperationException("The joined support has a nonregular parameter station.");
                return exterior.Faces.ToArray().Single(item => item.Face == face).IsReversed ? normal.Scale(-1) : normal;
            }
        }
    }

    [Test]
    public async Task Should_certify_the_native_width_for_the_closed_rolled_volume()
    {
        var stock = ReadRolledOnce();
        var s = Math.Sqrt(.5);
        var rounds = new BrepEdgeRound[] { new(Pick(stock, new(5, 0, 0)), 1), new(Pick(stock, new(1 - s, 0, -1 + s)), 1) };
        if (!BrepOperations.TryRoundSelectedEdgesWithRefusal(BrepConverter.ToRecordWithRadialUses(stock), rounds,
                out var record, out _, out _) || record is null)
            throw new InvalidOperationException("The ordinary selected concave chain must return its closed stock.");
        BrepConverter.ValidateRecord(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.TryGetVolumeEnclosure(1e-5, out var volume)).IsTrue();
        await Assert.That(volume.Enclosure.Sign).IsEqualTo(BrepVolumeSign.Positive);
        await Assert.That(volume.Enclosure.Lower).IsLessThanOrEqualTo(NativeVolume);
        await Assert.That(volume.Enclosure.Upper).IsGreaterThanOrEqualTo(NativeVolume);
        await Assert.That(volume.Enclosure.Width).IsLessThanOrEqualTo(1e-5);
    }

    [Test]
    public async Task Should_refuse_a_mass_attribute_on_the_retired_rib_without_publishing()
    {
        var stock = ReadRolledOnce();
        var s = Math.Sqrt(.5);
        var rib = Pick(stock, new(1 - s, 0, -1 + s));
        var guide = Pick(stock, new(5, 0, 0));
        var attribute = new BrepEdgeMassAttribute(2, 3);
        var record = BrepConverter.ToRecordWithRadialUses(stock.WithEdgeMassAttribute(rib, attribute));
        var before = JsonSerializer.Serialize(record);
        BrepEdgeRound[][] orders = [[new(guide, 1), new(rib, 1)], [new(rib, 1), new(guide, 1)]];
        foreach (var picks in orders)
        {
            var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(record, picks, out var result, out var made, out _);
            await Assert.That(accepted).IsFalse();
            await Assert.That(made.IsEmpty).IsTrue();
            await Assert.That(result).IsNull();
        }
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(before);
    }

    private static Brep ReadRolledOnce()
    {
        var stock = NativeThreeEdgeStairFirstRoundTests.ReadNativeStock();
        if (!BrepOperations.TryRoundSelectedEdgesWithRefusal(BrepConverter.ToRecordWithRadialUses(stock),
                [new(Pick(stock, new(0, -5, 0)), 1)], out var rounded, out _, out _) || rounded is null)
            throw new InvalidOperationException("The selected convex stair round must supply the second-stage stock.");
        BrepConverter.ValidateRecord(rounded);
        rounded.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(rounded, validateTopology: true);
    }

    private static BrepTrim Trim(Brep body, BrepEdgeUseReference use) =>
        body.GetLoop(body.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);

    private static bool IsMaterial(Brep body, Point3d point) =>
        body.ClassifyPoint(point, includeBoundary: false).Region is { } id && !body.GetRegion(id).IsVoid;

    private static BrepEdgeId Pick(Brep body, Point3d point) => body.ClosestEdgeTo(point)?.Edge ??
        throw new InvalidOperationException("The native selection witness did not find an edge.");
}
