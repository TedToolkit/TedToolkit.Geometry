// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the owner faces of stair_twin_of_four_edges in solidcore-ops/tests/blend.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class PlanarLedgeRolloverOwnerTrimTests
{
    private const double Tolerance = 5e-7;

    [Test]
    [Arguments(10d, 10d, false, true)]
    [Arguments(.75, 10d, false, false)]
    [Arguments(10d, .2, false, false)]
    [Arguments(10d, 10d, true, false)]
    public async Task Should_certify_the_same_two_original_owners_until_a_retained_boundary_interferes(
        double slabDepth, double riserHeight, bool bowRemovedTrim, bool accepts)
    {
        var stock = MakeStock(slabDepth, riserHeight);
        await Assert.That((stock.Faces.Length, stock.Edges.Length, stock.Vertices.Length)).IsEqualTo((9, 20, 13));
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var convexGuide = Pick(stock, new(0, -5, 0));
        var concaveGuide = Pick(stock, new(5, 0, 0));
        var convexFaces = stock.GetRadialEdgeUses(convexGuide).ToArray().Select(use => use.Face).ToArray();
        var concaveFaces = stock.GetRadialEdgeUses(concaveGuide).ToArray().Select(use => use.Face).ToArray();
        var cliff = convexFaces.Except(concaveFaces).Single();
        var front = concaveFaces.Except(convexFaces).Single();
        if (bowRemovedTrim)
            stock = BowRemovedTrim(stock, concaveGuide, front);
        var original = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock));
        var corner = Enumerable.Range(0, stock.Vertices.Length).Select(i => new BrepVertexId(i))
            .Single(vertex => stock.GetVertex(vertex).Point == default);
        var frontFace = stock.GetFace(front);
        var cliffFace = stock.GetFace(cliff);
        var prepared = ExactRoundBuilder.TryPreparePlanarLedgeRolloverGeometry(default, new(0, -1, 0), new(0, 0, 1),
            1, .4, cliffFace, frontFace, Tolerance, default, out var geometry);
        await Assert.That(prepared).IsTrue();
        if (geometry is null)
            throw new InvalidOperationException("The support geometry must exist before the original trims are checked.");

        var accepted = ExactRoundBuilder.TryPreparePlanarLedgeOwnerTrims(stock, cliff, front, corner, concaveGuide,
            geometry, Tolerance, default, out var proof);
        await Assert.That(accepted).IsEqualTo(accepts);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock))).IsEqualTo(original);
        if (!accepts)
        {
            await Assert.That(proof).IsNull();
            return;
        }
        if (proof is null)
            throw new InvalidOperationException("The intact stair must yield both owner trim certificates.");

        var crossing = geometry.Front.Curve.Evaluate(proof.FrontCrossing);
        var removedGuide = stock.GetEdge(concaveGuide);
        const double major = 1.4;
        var rise = Math.Sqrt(major * major - 1);
        await AssertNear(crossing, new(1 - rise, 0, 0));
        await AssertNear(removedGuide.Curve.Evaluate(proof.RemovedGuideParameter), crossing);
        await Assert.That(removedGuide.Interval.Min < proof.RemovedGuideParameter).IsTrue();
        await Assert.That(removedGuide.Interval.Max > proof.RemovedGuideParameter).IsTrue();
        await Assert.That(proof.SeamExtension.ControlPoints[0]).IsEqualTo(stock.GetVertex(corner).Point);
        await Assert.That(proof.SeamExtension.ControlPoints[^1]).IsEqualTo(geometry.Cliff.Curve.ControlPoints[^1]);

        for (var i = 0; i <= 4; i++)
        {
            var t = i / 4d;
            var seamPoint = proof.SeamExtension.Evaluate(t);
            var cliffUv = proof.CliffParameters.Evaluate(t);
            var frontUv = proof.FrontParameters.Evaluate(t);
            await AssertNear(cliffFace.Plane!.Evaluate(cliffUv.X, cliffUv.Y), seamPoint);
            await AssertNear(frontFace.Plane!.Evaluate(frontUv.X, frontUv.Y), seamPoint);
        }
    }

    private static Brep BowRemovedTrim(Brep stock, BrepEdgeId guide, BrepFaceId front)
    {
        var use = stock.GetRadialEdgeUses(guide).ToArray().Single(occurrence => occurrence.Face == front);
        var face = stock.GetFace(front);
        var loopId = face.Loops[use.LoopIndex];
        var loops = stock.Loops.ToArray();
        var loop = loops[loopId.Index];
        var trim = loop.GetTrim(use.TrimIndex);
        var span = stock.GetEdge(guide).Interval;
        var middle = stock.GetEdge(guide).Curve.Evaluate(span.Midpoint).Along(new(0, 0, 1), 2e-6);
        var uv = face.Plane!.GetParameters(middle);
        var bowed = new BSplineCurve(2, [trim.ParameterCurve.Evaluate(span.Min), new(uv.X, uv.Y, 0),
            trim.ParameterCurve.Evaluate(span.Max)], [span.Min, span.Min, span.Min, span.Max, span.Max, span.Max]);
        var replacements = Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
        replacements[use.TrimIndex] = trim with { ParameterCurve = bowed };
        loops[loopId.Index] = new(replacements);
        return new Brep(stock.Vertices.ToArray(), stock.Edges.ToArray(), loops, stock.Faces.ToArray(),
            stock.Shells.ToArray(), stock.Regions.ToArray(), stock.Tolerance);
    }

    private static Brep MakeStock(double slabDepth, double riserHeight)
    {
        static Brep Box(Vector3d origin, double x, double y, double z) =>
            BrepPrimitives.CreateBox(Frame3d.Identity.Translate(origin), x, y, z);

        var slab = Box(new(0, -10, -slabDepth), 10, 20, slabDepth);
        var riser = Box(default, 10, 10, riserHeight);
        var tool = Box(new(-5, 0, 0), 5, 10, riserHeight);
        var stock = Brep.Boolean(slab, riser, BrepBooleanOperation.Union).Imprint(tool);
        var record = BrepConverter.ToRecordWithRadialUses(stock);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(record, validateTopology: true);
    }

    private static BrepEdgeId Pick(Brep body, Point3d point) => Enumerable.Range(0, body.Edges.Length)
        .Select(i => new BrepEdgeId(i)).Single(id => body.ClosestPointOnEdge(id, point) is
            { Distance: <= 1e-8, EdgeParameter: { } t } && body.GetEdge(id).Interval is var range && range.Min < t && t < range.Max);

    private static async Task AssertNear(Point3d point, Point3d expected) =>
        await Assert.That(point.OffsetFrom(expected).Length).IsLessThanOrEqualTo(Tolerance);
}
