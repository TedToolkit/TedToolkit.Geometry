// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the original boss rail and cylinder chart in SolidCore #23835 before the opposed rails meet.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeRetainedCylinderRingInsertionTests
{
    private const double Tolerance = 1e-8;

    [Test]
    [Arguments(1d, 0d)]
    [Arguments(.5d, 0d)]
    [Arguments(1d, .0001d)]
    public async Task Should_prepare_the_axial_cut_on_the_original_full_turn_chart(double radius, double phase)
    {
        var (body, stock, ring, cylinder, seam, rail, swapped, axial) = Prepare(radius, phase);
        var oldFace = body.GetFace(cylinder);
        var oldSeam = body.GetEdge(seam);
        var oldLoop = body.GetLoop(oldFace.Loops[0]);
        var snapshot = JsonSerializer.Serialize(stock);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(oldFace.ModeledDomain).IsNull();
        await Assert.That(oldSeam.Interval.Min).IsEqualTo(1d / 6);
        await Assert.That(oldSeam.Interval.Max).IsEqualTo(1d);
        await Assert.That(ExactRoundBuilder.TryPrepareRetainedCylinderRingTrim(body, cylinder, ring, seam, rail, swapped,
            axial, Tolerance, default, out var result)).IsTrue();
        if (result is null || result.Face.ModeledDomain is not { } domain)
            throw new InvalidOperationException("The original cylinder and both authored seam uses must survive the axial cut.");
        await Assert.That(ReferenceEquals(oldFace.NurbsForm, result.Face.NurbsForm)).IsTrue();
        await Assert.That(result.Loop).IsEqualTo(oldFace.Loops[0]);
        await Assert.That(result.Seam).IsEqualTo(seam);
        await Assert.That(ReferenceEquals(oldSeam.Curve, result.ContinuedSeam.Curve)).IsTrue();
        await Assert.That(result.ContinuedSeam.Interval.Min).IsEqualTo((1 + radius) / 6).Within(1e-15);
        await Assert.That(result.ContinuedSeam.Interval.Max).IsEqualTo(oldSeam.Interval.Max);
        var newAxial = swapped ? domain.U : domain.V;
        var newAngular = swapped ? domain.V : domain.U;
        var oldAngular = swapped ? oldFace.Surface.ActiveSurfaceBounds.V : oldFace.Surface.ActiveSurfaceBounds.U;
        await Assert.That(newAxial.Min).IsEqualTo(1 + radius).Within(1e-14);
        await Assert.That(newAxial.Max).IsEqualTo(6d);
        await Assert.That(newAngular).IsEqualTo(oldAngular);

        var oldUses = body.GetRadialEdgeUses(seam).ToArray();
        await Assert.That(oldUses.Length).IsEqualTo(2);
        foreach (var occurrence in oldUses)
        {
            var original = oldLoop.GetTrim(occurrence.TrimIndex);
            var held = result.Trims[occurrence.TrimIndex];
            await Assert.That((held.Edge, held.IsReversed)).IsEqualTo((original.Edge, original.IsReversed));
            if (held.ParameterCurve is not BoundedUvCurve bounded)
                throw new InvalidOperationException("The held seam must keep both authored UV curve bases.");
            var basis = original.ParameterCurve is BoundedUvCurve oldWindow ? oldWindow.Source : original.ParameterCurve;
            await Assert.That(ReferenceEquals(bounded.Source, basis)).IsTrue();
            await Assert.That((bounded.DomainStart, bounded.DomainEnd))
                .IsEqualTo((result.ContinuedSeam.Interval.Min, result.ContinuedSeam.Interval.Max));
        }
        var far = Enumerable.Range(0, oldLoop.TrimCount).Select(oldLoop.GetTrim)
            .Single(use => use.Edge != ring && use.Edge != seam);
        await Assert.That(result.Trims.Single(use => use.Edge == far.Edge)).IsEqualTo(far);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body))).IsEqualTo(snapshot);
    }

    [Test]
    public async Task Should_refuse_a_supplied_station_that_does_not_match_the_actual_torus_and_keep_the_original_stock()
    {
        var (body, stock, ring, cylinder, seam, rail, swapped, _) = Prepare(1, 0);
        var original = JsonSerializer.Serialize(stock);
        await Assert.That(ExactRoundBuilder.TryPrepareRetainedCylinderRingTrim(body, cylinder, ring, seam, rail, swapped,
            3, Tolerance, default, out var falseStation)).IsFalse();
        await Assert.That(falseStation).IsNull();
        await Assert.That(ExactRoundBuilder.TryPrepareRetainedCylinderRingTrim(body, cylinder, ring, seam, rail, swapped,
            6, Tolerance, default, out var consumed)).IsFalse();
        await Assert.That(consumed).IsNull();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body))).IsEqualTo(original);
    }

    [Test]
    [Arguments(1d)]
    [Arguments(.5d)]
    public async Task Should_insert_one_closed_boss_round_and_keep_the_original_cylinder_window(double radius)
    {
        var (body, stock, ring, cylinder, seam, _, _, _) = Prepare(radius, 0);
        var before = JsonSerializer.Serialize(stock);
        var anchor = body.GetEdge(ring).StartVertex ?? throw new InvalidOperationException("The boss rim has one vertex.");
        var newContact = new BrepVertexId(body.Vertices.Length);
        var newFace = new BrepFaceId(body.Faces.Length);
        if (!ExactRoundBuilder.TryInsertCircularRound(body, ring, radius, out var circular, out var circularFace, Tolerance) ||
            !ExactRoundBuilder.TryInsertClosedRound(body, ring, radius, Tolerance, out var closed, out var closedFace))
            throw new InvalidOperationException("The literal sharp pocket must accept its isolated circular boss round.");

        await Assert.That((circularFace, closedFace)).IsEqualTo((newFace, newFace));
        var ringResult = BrepConverter.ToRecordWithRadialUses(circular);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(closed)))
            .IsEqualTo(JsonSerializer.Serialize(ringResult));
        await Assert.That(ReferenceEquals(body.GetEdge(seam).Curve, circular.GetEdge(seam).Curve)).IsTrue();
        await Assert.That(ReferenceEquals(body.GetFace(cylinder).NurbsForm, circular.GetFace(cylinder).NurbsForm)).IsTrue();
        // Only the split ring contributes new vertex zones. The far endpoint and all held vertex records stay authored.
        await Assert.That(circular.GetVertex(newContact).Tolerance).IsGreaterThan(0d);
        await Assert.That(circular.GetVertex(newContact).Tolerance).IsLessThan(Tolerance / 8);
        await Assert.That(circular.GetVertex(anchor).Tolerance).IsLessThan(Tolerance / 8);
        for (var i = 0; i < stock.Vertices.Length; i++)
            if (i != anchor.Index)
                await Assert.That(ringResult.Vertices[i]).IsEqualTo(stock.Vertices[i]);
        for (var i = 0; i < stock.Edges.Length; i++)
            if (i != ring.Index && i != seam.Index)
                await Assert.That(JsonSerializer.Serialize(ringResult.Edges[i])).IsEqualTo(JsonSerializer.Serialize(stock.Edges[i]));

        if (!BrepOperations.TryRoundSelectedEdgesWithRefusal(stock, [new(ring, radius)],
                out var portable, out var made, out var refusal))
            throw new InvalidOperationException($"The portable isolated circular boss round was refused: {refusal}.");
        await Assert.That(made.ToArray()).IsEquivalentTo(new[] { newFace });
        await Assert.That(refusal).IsNull();
        await Assert.That(JsonSerializer.Serialize(portable.Edges[seam.Index])).IsEqualTo(JsonSerializer.Serialize(ringResult.Edges[seam.Index]));
        await Assert.That(portable.Vertices[newContact.Index]).IsEqualTo(ringResult.Vertices[newContact.Index]);
        var model = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(portable))
            ?? throw new InvalidOperationException("The result must survive strict record exchange.");
        BrepConverter.ValidateRecord(model);
        model.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(model, validateTopology: true);
        await Assert.That(restored.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(restored.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That((model.Faces.Length, model.Edges.Length, model.Vertices.Length, model.Loops.Length)).IsEqualTo((14, 29, 19, 16));
        var area = Math.PI * radius * radius / 4;
        var addedVolume = Math.Tau * (radius * radius * (5 + radius / 2) - area * (5 + radius - 4 * radius / (3 * Math.PI)));
        await Assert.That(restored.GetVolume(Tolerance) - body.GetVolume(Tolerance)).IsEqualTo(addedVolume).Within(2e-6);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body))).IsEqualTo(before);
    }

    private static (Brep Body, BrepRecord Stock, BrepEdgeId Ring, BrepFaceId Cylinder, BrepEdgeId Seam,
        BrepEdge Rail, bool Swapped, double Axial) Prepare(double radius, double phase)
    {
        var stock = BrepOperations.Boolean(Record(Box(new(-45, -45, 0), 90, 90, 8)),
            Record(Box(new(-20, -20, 3), 40, 40, 8)), BrepBooleanOperation.Difference) ??
            throw new InvalidOperationException("The source pocket must subtract normally.");
        var x = 15 - 2 * radius;
        var frame = Frame3d.Identity.Translate(new(x, 0, 2));
        var boss = phase == 0 ? BrepPrimitives.CreateCylinder(frame, 5, 6) :
            BrepPrimitives.CreateExtrusion([new CircularArc3d(new Circle3d(frame, 5), phase, phase + Math.Tau)], new(0, 0, 1), 6);
        var merged = BrepOperations.Boolean(stock, Record(boss), BrepBooleanOperation.Union) ??
            throw new InvalidOperationException("The source cylinder must join the pocket normally.");
        BrepConverter.ValidateRecord(merged);
        merged.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(merged, validateTopology: true);
        var ring = body.ClosestEdgeTo(new(x, 5, 3))?.Edge ?? throw new InvalidOperationException("The original cyclic guide was lost.");
        var source = body.GetEdge(ring);
        if (!body.TryTraceRollingBallSpine(ring, radius, out var spine, Tolerance / 16) || !spine.IsClosed ||
            !spine.TryCreateToroidalRoundSheet(source.Interval, Tolerance, out var sheet) ||
            !spine.TryEvaluate(source.Interval.Midpoint, out var at))
            throw new InvalidOperationException("The original guide must produce its actual torus section.");
        var uses = body.GetRadialEdgeUses(ring).ToArray();
        var ownerIndex = Array.FindIndex(uses, item => body.GetFace(item.Face).SurfaceLabel is CylinderFaceLabel);
        var owner = uses[ownerIndex];
        var face = body.GetFace(owner.Face);
        var loop = body.GetLoop(face.Loops[owner.LoopIndex]);
        var seam = loop.Edges.ToArray().GroupBy(item => item.Edge).Single(group => group.Count() == 2).Key;
        var swapped = phase != 0;
        var uv = ownerIndex == 0 ? at.FirstParameters : at.SecondParameters;
        return (body, merged, ring, owner.Face, seam, sheet.GetEdge(new(ownerIndex)), swapped, swapped ? uv.X : uv.Y);

        static Brep Box(Point3d start, double dx, double dy, double dz) => BrepPrimitives.CreateBox(
            Frame3d.Identity.Translate(start.OffsetFrom(default)), dx, dy, dz);
        static BrepRecord Record(Brep solid) => BrepConverter.ToRecordWithRadialUses(solid);
    }
}
