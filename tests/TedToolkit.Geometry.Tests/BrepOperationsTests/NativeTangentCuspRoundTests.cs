// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the two preparatory rounds in chamfer_chain_ending_at_single_branch_tangent_cusp_builds_both_hands.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeTangentCuspRoundTests
{
    private const double Tolerance = 1e-8;
    private const double PreviousRadius = 1.5;

    [Test]
    [Arguments(0d)]
    [Arguments(20d)]
    public async Task Should_round_the_bevel_wall_up_to_its_original_tangent_cylinder(double yFace)
    {
        var (original, stock, guide) = ReadStock(yFace);
        var snapshot = JsonSerializer.Serialize(original);
        await CheckSolid(stock);
        var previousFace = Enumerable.Range(0, stock.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => stock.GetFace(id).SurfaceLabel is CylinderFaceLabel { Radius: PreviousRadius });
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(stock, guide, 1, out var candidate, out var added, Tolerance)).IsTrue();
        if (candidate is null)
            throw new InvalidOperationException("The original cylinder must carry the single tangent branch of the new end rib.");
        await Assert.That(added).IsEqualTo(new BrepFaceId(stock.Faces.Length));
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock))).IsEqualTo(snapshot);
        var (exchanged, rounded) = Exchange(candidate);
        await CheckSolid(rounded);
        await Assert.That((rounded.Faces.Length, rounded.Edges.Length, rounded.Vertices.Length, rounded.Loops.Length))
            .IsEqualTo((9, 21, 14, 9));
        await Assert.That(rounded.GetFace(added).SurfaceLabel is CylinderFaceLabel { Radius: 1 }).IsTrue();
        await Assert.That(Math.Abs(rounded.GetVolume(1e-9) - (stock.GetVolume(1e-9) - EndDebit()))).IsLessThan(2e-6);
        for (var i = 0; i < original.Faces.Length; i++)
            await Assert.That(JsonSerializer.Serialize(exchanged.Faces[i])).IsEqualTo(JsonSerializer.Serialize(original.Faces[i]));

        var roundEdges = rounded.GetFaceEdgeIds(added);
        await Assert.That(roundEdges.Length).IsEqualTo(4);
        var ribId = roundEdges.Intersect(rounded.GetFaceEdgeIds(previousFace)).Single();
        var rib = rounded.GetEdge(ribId);
        await Assert.That(rounded.GetRadialEdgeUses(ribId).ToArray().Select(use => use.Face).ToHashSet()
            .SetEquals([previousFace, added])).IsTrue();
        foreach (var id in roundEdges)
            await Assert.That(rounded.TryBoundEdgeTrimGap(id, Tolerance, out var gap) && gap <= Tolerance).IsTrue();

        var tangent = Math.Tan(Math.PI / 8);
        var inset = tangent / Math.Sqrt(2);
        var centerY = yFace == 0 ? PreviousRadius : yFace - PreviousRadius;
        var hand = yFace == 0 ? -1 : 1;
        var firstPoint = rib.Curve.Evaluate(rib.Interval.Min);
        var lastPoint = rib.Curve.Evaluate(rib.Interval.Max, SplineKnotSide.Left);
        var tangentStarts = firstPoint.X > lastPoint.X;
        var (touch, cut) = tangentStarts ? (firstPoint, lastPoint) : (lastPoint, firstPoint);
        var reach = Math.Sqrt(2 * PreviousRadius * inset - inset * inset);
        await Assert.That(touch.OffsetFrom(new Point3d(20, centerY, 14 - tangent)).Length).IsLessThan(Tolerance);
        await Assert.That(cut.OffsetFrom(new Point3d(20 - inset, centerY + hand * reach, 14 + inset)).Length).IsLessThan(Tolerance);
        var jet = tangentStarts ? rib.Curve.EvaluateJet(rib.Interval.Min, SplineKnotSide.Right) :
            rib.Curve.EvaluateJet(rib.Interval.Max, SplineKnotSide.Left);
        var direction = jet.FirstDerivative.Scale(tangentStarts ? 1 : -1);
        await Assert.That(direction.Z > 0 && direction.Y * hand > 0).IsTrue();
        await Assert.That(Math.Abs(direction.Y / direction.Z)).IsEqualTo(Math.Sqrt(PreviousRadius)).Within(2e-4);
        await CheckHeldClocks(original, stock, exchanged, rounded, guide, expectReversed: yFace == 20);
    }

    [Test]
    [Arguments(0d)]
    [Arguments(20d)]
    public async Task Should_publish_both_rounds_through_the_ordinary_portable_path(double yFace)
    {
        var (bevel, stock) = ReadBeveledStock();
        var vertical = Pick(stock, new(20, yFace, 7));
        await Assert.That(BrepOperations.TryRoundSelectedEdges(bevel, [new(vertical, PreviousRadius)], out var first, out _)).IsTrue();
        if (first is null)
            throw new InvalidOperationException("Expected the portable upright round.");
        first.ValidateTopology(requireMatchingTrimParameters: true);
        var firstBody = BrepConverter.ToKernel(first, validateTopology: true);
        var snapshot = JsonSerializer.Serialize(first);
        var guide = Pick(firstBody, new(20, 10, 14));

        await Assert.That(BrepOperations.TryRoundSelectedEdges(first, [new(guide, 1)], out var second, out var added)).IsTrue();
        if (second is null)
            throw new InvalidOperationException("Expected the portable tangent end round.");
        second.ValidateTopology(requireMatchingTrimParameters: true);
        var rounded = BrepConverter.ToKernel(second, validateTopology: true);
        await CheckSolid(rounded);
        await Assert.That((rounded.Faces.Length, rounded.Edges.Length, rounded.Vertices.Length, rounded.Loops.Length))
            .IsEqualTo((9, 21, 14, 9));
        await Assert.That(added.Single().Index).IsEqualTo(firstBody.Faces.Length);
        await Assert.That(rounded.GetVolume(1e-9)).IsEqualTo(firstBody.GetVolume(1e-9) - EndDebit()).Within(2e-6);
        await Assert.That(JsonSerializer.Serialize(first)).IsEqualTo(snapshot);

        var seed = Pick(rounded, new(16.25, yFace, 17.75));
        var chain = BrepOperations.FindTangentEdgeChain(second, [seed], Math.PI / 90, []);
        await Assert.That(chain.Members.Length).IsEqualTo(3);
        await Assert.That(chain.UndecidedEdges.IsEmpty).IsTrue();
    }

    [Test]
    [Arguments(0d)]
    [Arguments(20d)]
    public async Task Should_refuse_a_round_beyond_the_single_branch_without_editing_either_support(double yFace)
    {
        var (record, stock, guide) = ReadStock(yFace);
        var snapshot = JsonSerializer.Serialize(record);
        await CheckSolid(stock);
        // This inset runs beyond the quarter-cylinder's held angular chart.
        const double outside = 5.25;
        await Assert.That(outside * Math.Tan(Math.PI / 8) / Math.Sqrt(2) > PreviousRadius).IsTrue();
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(stock, guide, outside, out var candidate, out _, Tolerance)).IsFalse();
        await Assert.That(candidate).IsNull();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock))).IsEqualTo(snapshot);
    }

    [Test]
    public async Task Should_refuse_a_tolerance_close_cylinder_chart_that_excludes_the_original_tangent_generator()
    {
        var (_, stock, guide) = ReadStock(0);
        var capId = new BrepFaceId(stock.Faces.Length - 1);
        var cap = stock.GetFace(capId);
        if (cap.SurfaceLabel is not CylinderFaceLabel cylinder)
            throw new InvalidOperationException("The first round must have the original tangent cylinder chart.");
        var corner = cap.Surface.Evaluate(0, 0);
        await Assert.That(corner).IsEqualTo(new Point3d(20, 1.5, 14));
        var shift = Transform3d.CreateAxisRotation(cylinder.Frame.Origin, new(0, 0, 1), -1e-10);
        var moved = cap.Surface.Transform(shift);
        await Assert.That(moved.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius))).IsTrue();
        var movedCorner = moved.Evaluate(0, 0);
        await Assert.That(corner.Y - movedCorner.Y).IsGreaterThan(1e-10);
        await Assert.That(corner.OffsetFrom(movedCorner).Length).IsLessThan(Tolerance / 16);

        // The stored patch stays on the same analytic cylinder and within the original
        // entity gaps, but the active branch now starts past the tangent ruling.
        var faces = stock.Faces.ToArray();
        faces[capId.Index] = new(moved, cap.Loops.ToArray(), cap.FirstSideIsReversed, modeledDomain: cap.ModeledDomain,
            surfaceLabel: cylinder);
        var vertices = stock.Vertices.ToArray();
        var edges = stock.Edges.ToArray();
        var capEdges = stock.GetFaceEdgeIds(capId);
        foreach (var id in capEdges)
        {
            edges[id.Index] = edges[id.Index] with { Tolerance = 2e-9 };
            var edge = edges[id.Index];
            var a = edge.StartVertex!.Value.Index;
            var b = edge.EndVertex!.Value.Index;
            vertices[a] = vertices[a] with { Tolerance = 2e-9 };
            vertices[b] = vertices[b] with { Tolerance = 2e-9 };
        }
        var radial = Enumerable.Range(0, stock.Edges.Length).Select(stock.GetAuthoredRadialUses).ToArray();
        var shifted = new Brep(vertices, edges, stock.Loops.ToArray(), faces, stock.Shells.ToArray(),
            stock.Regions.ToArray(), radial, tolerance: stock.Tolerance);
        var (record, read) = Exchange(shifted);
        var snapshot = JsonSerializer.Serialize(record);
        await CheckSolid(read);
        foreach (var id in capEdges)
            await Assert.That(read.TryBoundEdgeTrimGap(id, Tolerance, out var gap) && gap <= Tolerance).IsTrue();
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(read, guide, 1, out var failed, out _, Tolerance)).IsFalse();
        await Assert.That(failed).IsNull();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(read))).IsEqualTo(snapshot);
    }

    private static async Task CheckHeldClocks(BrepRecord before, Brep stock, BrepRecord after, Brep rounded, BrepEdgeId guide,
        bool expectReversed)
    {
        var selected = stock.GetEdge(guide);
        var edited = 0;
        var reversed = 0;
        for (var i = 0; i < stock.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            if (id == guide)
                continue;
            var original = stock.GetEdge(id);
            var fromStart = original.StartVertex == selected.StartVertex || original.StartVertex == selected.EndVertex;
            var fromEnd = original.EndVertex == selected.StartVertex || original.EndVertex == selected.EndVertex;
            if (!fromStart && !fromEnd)
                continue;
            edited++;
            var restricted = rounded.GetEdge(id).Interval;
            await Assert.That(fromStart
                ? original.Interval.Min < restricted.Min && original.Interval.Max == restricted.Max
                : original.Interval.Min == restricted.Min && restricted.Max < original.Interval.Max).IsTrue();
            await Assert.That(JsonSerializer.Serialize(after.Edges[i].Curve)).IsEqualTo(JsonSerializer.Serialize(before.Edges[i].Curve));
            await Assert.That(after.Edges[i].IsRayTraversalReversed).IsEqualTo(before.Edges[i].IsRayTraversalReversed);
            if (before.Edges[i].IsRayTraversalReversed)
                reversed++;
            await Assert.That(rounded.TryBoundEdgeTrimGap(id, Tolerance, out var gap) && gap <= Tolerance).IsTrue();
            var uses = rounded.GetRadialEdgeUses(id).ToArray();
            await Assert.That(uses.Length).IsEqualTo(2);
            foreach (var use in stock.GetRadialEdgeUses(id).ToArray())
            {
                var heldUse = uses.Single(held => held.Face == use.Face && held.LoopIndex == use.LoopIndex && held.IsUpper == use.IsUpper);
                var old = ReadTrim(stock, use);
                var held = ReadTrim(rounded, heldUse);
                await Assert.That((held.DomainStart, held.DomainEnd)).IsEqualTo((restricted.Min, restricted.Max));
                foreach (var fraction in new[] { 0d, .25, .5, .75, 1d })
                {
                    var station = restricted.Evaluate(fraction);
                    await Assert.That(held.Evaluate(station).OffsetFrom(old.Evaluate(station)).Length).IsLessThan(1e-12);
                }
            }
        }
        await Assert.That(edited).IsEqualTo(4);
        if (expectReversed)
            await Assert.That(reversed).IsGreaterThan(0);
    }

    private static (BrepRecord Record, Brep Body, BrepEdgeId Guide) ReadStock(double yFace)
    {
        var (_, stock) = ReadBeveledStock();
        var vertical = Pick(stock, new(20, yFace, 7));
        if (!ExactRoundBuilder.TryInsertOpenRound(stock, vertical, PreviousRadius, out var first, out _, Tolerance))
            throw new InvalidOperationException("The ordinary R1.5 round must reach the original bevel.");
        var (record, rounded) = Exchange(first);
        return (record, rounded, Pick(rounded, new(20, 10, 14)));
    }

    private static (BrepRecord Record, Brep Body) ReadBeveledStock()
    {
        var (box, stock) = Exchange(BrepPrimitives.CreateBox(Frame3d.Identity, 20, 20, 20));
        var top = Pick(stock, new(20, 10, 20));
        if (!BrepOperations.TryChamferOpenEdge(box, top, 6, out var bevel, out _, out _))
            throw new InvalidOperationException("The ordinary initial D6 chamfer must build.");
        return (bevel, BrepConverter.ToKernel(bevel, validateTopology: true));
    }

    private static BrepEdgeId Pick(Brep body, Point3d point) => body.ClosestEdgeTo(point)?.Edge ??
        throw new InvalidOperationException("The native guide must remain selectable.");

    private static (BrepRecord Record, Brep Body) Exchange(Brep body)
    {
        var record = BrepConverter.ToRecordWithRadialUses(body);
        var copy = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record)) ??
            throw new InvalidOperationException("The body must survive portable exchange.");
        BrepConverter.ValidateRecord(copy);
        copy.ValidateTopology(requireMatchingTrimParameters: true);
        return (copy, BrepConverter.ToKernel(copy, validateTopology: true));
    }

    private static ICurve3d ReadTrim(Brep body, BrepEdgeUseReference use) =>
        body.GetLoop(body.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;

    private static async Task CheckSolid(Brep body)
    {
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
    }

    private static double EndDebit()
    {
        var tangent = Math.Tan(Math.PI / 8);
        var limit = Math.Sqrt(tangent / Math.Sqrt(2));
        const int intervals = 1024;
        var sum = 0d;
        // The section's axial width grows past the old endpoint. Substitute
        // inset = station squared in its area integral to remove the endpoint root.
        for (var i = 0; i <= intervals; i++)
        {
            var station = limit * i / intervals;
            var inset = station * station;
            var height = tangent + inset - Math.Sqrt(2 * inset - inset * inset);
            var span = 20 - PreviousRadius + Math.Sqrt(2 * PreviousRadius * inset - inset * inset);
            var weight = i is 0 or intervals ? 1 : i % 2 == 0 ? 2 : 4;
            sum += weight * 2 * station * height * span;
        }
        return sum * limit / (3 * intervals);
    }
}
