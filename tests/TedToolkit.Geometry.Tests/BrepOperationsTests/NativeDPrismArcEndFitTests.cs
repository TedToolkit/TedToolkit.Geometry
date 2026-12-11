// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays round_end_past_side_edge.rs::a_round_on_an_arc_running_under_a_block_names_the_radius_that_fits.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeDPrismArcEndFitTests
{
    private const double Tolerance = 1e-8;

    [Test]
    [Arguments(2.5, ExactRoundBuilder.DPrismArcEndRelation.Clear)]
    [Arguments(3d, ExactRoundBuilder.DPrismArcEndRelation.Beyond)]
    [Arguments(2.895313643850727, ExactRoundBuilder.DPrismArcEndRelation.AtLimit)]
    public async Task Should_measure_the_circular_end_to_the_original_block_stop(double radius, ExactRoundBuilder.DPrismArcEndRelation relation)
    {
        var stock = MakeStock(out var guide);
        var before = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock));
        var recognized = ExactRoundBuilder.TryPrepareDPrismArcEndFit(stock, guide, radius, Tolerance, out var fit);
        await Assert.That(recognized).IsTrue();
        if (fit is null)
            throw new InvalidOperationException("The stock must expose both sides of the selected end.");
        await Assert.That(fit.Relation).IsEqualTo(relation);
        await Assert.That(fit.FittingRadius).IsEqualTo(12.5 - Math.Sqrt(92.25)).Within(1e-10);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock))).IsEqualTo(before);
        await Assert.That(stock.GetFace(fit.BottomOwner).Loops[0]).IsEqualTo(fit.BottomLoop);
        var uses = stock.GetLoop(fit.BottomLoop).Edges.ToArray();
        await Assert.That(fit.First.CapSide).IsNotEqualTo(fit.Last.CapSide);
        await Assert.That(fit.First.CylinderSide).IsNotEqualTo(fit.Last.CylinderSide);
        await Assert.That(new[] { fit.First.CapSide, fit.First.CylinderSide, fit.Last.CapSide, fit.Last.CylinderSide }
            .All(id => uses.Count(use => use.Edge == id) == 1)).IsTrue();
        foreach (var end in new[] { fit.First, fit.Last })
        {
            var sign = Math.Sign(stock.GetVertex(end.Corner).Point.X);
            await Near(end.Stop, new(sign * 6, 0, -7.5));
            await Near(end.CapContact, new(sign * Math.Sqrt(Math.Pow(12.5 - radius, 2) - 56.25), 0, -7.5));
            await Near(end.CylinderContact, new(sign * 10, radius, -7.5));
            if (relation == ExactRoundBuilder.DPrismArcEndRelation.AtLimit)
                await Near(end.CapContact, end.Stop);
            else
                await Assert.That(Math.Abs(end.CapContact.X) > Math.Abs(end.Stop.X)).IsEqualTo(relation == ExactRoundBuilder.DPrismArcEndRelation.Clear);
        }

        if (relation != ExactRoundBuilder.DPrismArcEndRelation.Clear)
        {
            await Assert.That(fit.Label).IsNull();
            await Assert.That(fit.Form).IsNull();
            await Assert.That(fit.FirstRib).IsNull();
            await Assert.That(fit.LastRib).IsNull();
            return;
        }
        if (fit is not { Label: { } torus, Form: { } form, FirstRib: { } first, LastRib: { } last })
            throw new InvalidOperationException("A clear cut needs both bounded torus sections.");
        await Assert.That(torus.MajorRadius).IsEqualTo(10d).Within(1e-10);
        await Assert.That(torus.MinorRadius).IsEqualTo(radius);
        await Assert.That(form.Spline.LiesOnAnalyticSupport(new ToroidalSurface3d(torus.Frame, torus.MajorRadius, radius))).IsTrue();
        var bottom = stock.GetFace(fit.BottomOwner);
        if (!AffineSurfaceChart.TryCreate(bottom.Surface, out var chart))
            throw new InvalidOperationException("The two ribs must lift into the same authored planar chart.");
        foreach (var (cut, site) in new[] { (first, fit.First), (last, fit.Last) })
        {
            var curve = cut.Curve;
            await Assert.That(cut.PlaneLiftDeviationBound).IsLessThanOrEqualTo(Tolerance);
            await Assert.That(cut.TorusLiftDeviationBound).IsLessThanOrEqualTo(Tolerance);
            var near = cut.TorusParameters.Evaluate(curve.DomainStart);
            var far = cut.TorusParameters.Evaluate(curve.DomainEnd);
            await Assert.That(new ParameterInterval(near.Y, far.Y)).IsEqualTo(form.ModeledDomain.V);
            var cap = near.Y == form.ModeledDomain.V.Max ? curve.Evaluate(curve.DomainStart) : curve.Evaluate(curve.DomainEnd);
            var wall = near.Y == form.ModeledDomain.V.Min ? curve.Evaluate(curve.DomainStart) : curve.Evaluate(curve.DomainEnd);
            await Assert.That(cap.OffsetFrom(site.CapContact).Length).IsLessThanOrEqualTo(1e-12);
            await Assert.That(wall.OffsetFrom(site.CylinderContact).Length).IsLessThanOrEqualTo(1e-12);
            var side = Math.Sign(site.CapContact.X);
            foreach (var fraction in new[] { 0d, .25, .5, .75, 1d })
            {
                var t = double.Lerp(curve.DomainStart, curve.DomainEnd, fraction);
                var point = curve.Evaluate(t);
                var onBand = cut.TorusParameters.Evaluate(t);
                var uv = cut.PlaneParameters.Evaluate(t);
                await Near(form.Spline.Evaluate(onBand.X, onBand.Y), point);
                await Near(bottom.Surface.Evaluate(uv.X, uv.Y), point);
                await Assert.That(new Bounds2d(chart.U, chart.V).Contains(new Point2d(uv.X, uv.Y))).IsTrue();
                await Assert.That(side * point.X).IsGreaterThan(6d);
            }
        }
        foreach (var (point, isVoid) in new (Point3d, bool)[] { (new(0, -2.5, -6), false), (new(8, 1, -7), false),
                     (new(-8, 1, -7), false), (new(8, -1, -7), true), (new(0, 10, 13), true) })
        {
            var membership = stock.ClassifyPoint(point, includeBoundary: false);
            if (membership.Region is not { } region)
                throw new InvalidOperationException("The source material witness must be resolved.");
            await Assert.That(stock.GetRegion(region).IsVoid).IsEqualTo(isVoid);
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_join_both_torus_ribs_into_the_same_original_bottom_loop(bool reverseGuide)
    {
        var stock = MakeStock(out var guide);
        if (reverseGuide)
            stock = ReverseGuideClock(stock, guide);
        const double radius = 2.5;
        var before = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock));
        if (!ExactRoundBuilder.TryPrepareDPrismArcEndFit(stock, guide, radius, Tolerance, out var fit))
            throw new InvalidOperationException("Both original bottom slots must be recognized.");
        var accepted = ExactRoundBuilder.TryRoundDPrismArcEnd(stock, guide, radius, Tolerance, out var rounded, out var face);
        await Assert.That(accepted).IsTrue();
        if (rounded is null)
            throw new InvalidOperationException("The native radius must connect both bottom sites in one outward round.");
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock))).IsEqualTo(before);
        await Assert.That(face).IsEqualTo(new BrepFaceId(stock.Faces.Length));
        await Assert.That((rounded.Faces.Length, rounded.Edges.Length, rounded.Vertices.Length, rounded.Loops.Length)).IsEqualTo((9, 21, 14, 9));
        await Assert.That(rounded.GetFace(fit.FrontOwner)).IsSameReferenceAs(stock.GetFace(fit.FrontOwner));
        await Assert.That(rounded.GetFace(fit.CylinderOwner)).IsSameReferenceAs(stock.GetFace(fit.CylinderOwner));
        await Assert.That(rounded.GetFace(fit.BottomOwner)).IsSameReferenceAs(stock.GetFace(fit.BottomOwner));
        await Assert.That(rounded.GetLoop(fit.BottomLoop).TrimCount).IsEqualTo(stock.GetLoop(fit.BottomLoop).TrimCount + 2);
        foreach (var id in new[] { fit.First.CapSide, fit.First.CylinderSide, fit.Last.CapSide, fit.Last.CylinderSide })
        {
            var old = stock.GetEdge(id);
            var edge = rounded.GetEdge(id);
            await Assert.That(edge.Curve).IsSameReferenceAs(old.Curve);
            await Assert.That(edge.Interval.Min >= old.Interval.Min && edge.Interval.Max <= old.Interval.Max &&
                edge.Interval.Length < old.Interval.Length).IsTrue();
            foreach (var use in rounded.GetRadialEdgeUses(id).ToArray())
            {
                var prior = stock.GetRadialEdgeUses(id).ToArray().Single(item => item.Face == use.Face);
                var original = Trim(stock, prior).ParameterCurve;
                if (Trim(rounded, use).ParameterCurve is not BoundedUvCurve edited)
                    throw new InvalidOperationException("Clipped uses must preserve their original pcurve basis.");
                await Assert.That(edited.Source).IsSameReferenceAs(original is BoundedUvCurve bounded ? bounded.Source : original);
                await Assert.That(edge.Interval.HasSameBounds(edited.DomainStart, edited.DomainEnd)).IsTrue();
            }
        }
        foreach (var id in Enumerable.Range(0, stock.Faces.Length).Select(index => new BrepFaceId(index))
                     .Where(id => id != fit.FrontOwner && id != fit.CylinderOwner && id != fit.BottomOwner))
        {
            await Assert.That(rounded.GetFace(id)).IsSameReferenceAs(stock.GetFace(id));
            var loop = stock.GetFace(id).Loops[0];
            await Assert.That(rounded.GetLoop(loop)).IsSameReferenceAs(stock.GetLoop(loop));
        }

        var record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(rounded))) ??
            throw new InvalidOperationException("The completed corner must survive strict exchange.");
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(result.GetVolume(1e-9)).IsEqualTo(8557.59440000257).Within(2e-5);
        var boundary = result.GetFaceEdgeIds(face).ToArray();
        await Assert.That(boundary.Length).IsEqualTo(4);
        var ribs = boundary.Where(id => result.GetRadialEdgeUses(id).ToArray().Any(use => use.Face == fit.BottomOwner)).ToArray();
        await Assert.That(ribs.Length).IsEqualTo(2);
        foreach (var id in boundary.Except(ribs))
            await Assert.That(result.TryBoundEdgeTrimGap(id, Tolerance, out _)).IsTrue();
        foreach (var id in ribs)
        {
            var original = rounded.GetEdge(id);
            var read = result.GetEdge(id);
            await Assert.That(read.Interval).IsEqualTo(original.Interval);
            await Assert.That(JsonSerializer.Serialize(CurveConverter.ToRecord(read.Curve)))
                .IsEqualTo(JsonSerializer.Serialize(CurveConverter.ToRecord(original.Curve)));
            var uses = result.GetRadialEdgeUses(id).ToArray();
            await Assert.That(uses.Length).IsEqualTo(2);
            foreach (var use in uses)
            {
                var current = Trim(result, use).ParameterCurve;
                var prior = rounded.GetRadialEdgeUses(id).ToArray().Single(item => item.Face == use.Face);
                await Assert.That(read.Interval.HasSameBounds(current.DomainStart, current.DomainEnd)).IsTrue();
                await Assert.That(JsonSerializer.Serialize(CurveConverter.ToRecord(current)))
                    .IsEqualTo(JsonSerializer.Serialize(CurveConverter.ToRecord(Trim(rounded, prior).ParameterCurve)));
            }
        }
        var cylinderRail = boundary.Single(id => result.GetRadialEdgeUses(id).ToArray().Any(use => use.Face == fit.CylinderOwner));
        await Assert.That(result.GetEdge(cylinderRail).Interval).IsEqualTo(stock.GetEdge(guide).Interval);
        foreach (var station in new[] { 0d, .25, .5, .75, 1d })
            await Near(result.GetEdge(cylinderRail).Curve.Evaluate(station),
                stock.GetEdge(guide).Curve.Evaluate(station).Along(new(0, 1, 0), radius));
        await Assert.That(IsMaterial(stock, new(0, .5, 12.1))).IsTrue();
        await Assert.That(IsMaterial(result, new(0, .5, 12.1))).IsFalse();
        await Assert.That(IsMaterial(result, new(0, .5, 11))).IsTrue();
        await Assert.That(IsMaterial(result, new(0, -2.5, -6))).IsTrue();
    }

    [Test]
    [Arguments(2.5, true)]
    [Arguments(3d, false)]
    public async Task Should_publish_the_selected_d_prism_arc_or_its_exclusive_end_limit(double radius, bool fits)
    {
        var stock = MakeStock(out var guide);
        var source = BrepConverter.ToRecordWithRadialUses(stock);
        var before = JsonSerializer.Serialize(source);
        var kernelAccepted = ExactRoundBuilder.TryInsertOpenRound(stock, guide, radius, out var body, out var face, Tolerance);
        var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(source, [new(guide, radius)], out var portable, out var faces, out var refusal);
        await Assert.That(kernelAccepted).IsEqualTo(fits);
        await Assert.That(accepted).IsEqualTo(fits);
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock))).IsEqualTo(before);
        if (!fits)
        {
            await Assert.That(body).IsNull();
            await Assert.That(portable).IsNull();
            await Assert.That(faces.IsEmpty).IsTrue();
            if (refusal is not BrepSelectedRoundRefusal.ArcEndPastSideEdge limit)
                throw new InvalidOperationException("The selected arc must report its proved local clearance limit.");
            await Assert.That(limit.Edge).IsEqualTo(guide);
            await Assert.That(limit.RadiusLimit).IsEqualTo(12.5 - Math.Sqrt(92.25)).Within(1e-10);
            await Assert.That(limit.RadiusLimit).IsLessThan(radius);
            return;
        }

        await Assert.That(refusal).IsNull();
        if (body is null || portable is null)
            throw new InvalidOperationException("Both ordinary entries must publish the completed round.");
        await Assert.That(face).IsEqualTo(new BrepFaceId(stock.Faces.Length));
        await Assert.That(faces.SequenceEqual([face])).IsTrue();
        var transfer = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(portable)) ??
            throw new InvalidOperationException("The selected round must survive portable exchange.");
        transfer.ValidateTopology(requireMatchingTrimParameters: true);
        var read = BrepConverter.ToKernel(transfer, validateTopology: true);
        await Assert.That(read.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(read.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(read.GetVolume(1e-9)).IsEqualTo(8557.59440000257).Within(2e-5);
        foreach (var result in new[] { body, read })
        {
            if (result.GetFace(face).SurfaceLabel is not TorusFaceLabel torus)
                throw new InvalidOperationException("The only added face must retain its torus support.");
            await Assert.That(torus.MajorRadius).IsEqualTo(10d).Within(1e-10);
            await Assert.That(torus.MinorRadius).IsEqualTo(radius);
        }
    }

    [Test]
    public async Task Should_refuse_a_rib_whose_clearance_to_the_block_is_less_than_the_model_tolerance()
    {
        var stock = MakeStock(out var guide);
        var radius = 12.5 - Math.Sqrt(92.25) - 1e-9;
        var accepted = ExactRoundBuilder.TryRoundDPrismArcEnd(stock, guide, radius, Tolerance, out var rounded, out _);
        await Assert.That(accepted).IsFalse();
        await Assert.That(rounded).IsNull();
    }

    private static Brep MakeStock(out BrepEdgeId guide)
    {
        if (!Frame3d.TryCreateOrthonormal(default, new(1, 0, 0), new(0, 0, 1), out var frame))
            throw new InvalidOperationException("The D profile must use the native XZ placement.");
        var end = Math.Asin(.6);
        var arc = new CircularArc3d(new(frame, 12.5), -end, Math.PI + end).ToBSplineCurve();
        var chord = new LineSegment3d(new(-10, 0, -7.5), new(10, 0, -7.5)).ToBSplineCurve();
        var prism = BrepPrimitives.CreateLinearSweep([arc, chord], new(0, 1, 0), 20, tolerance: Tolerance);
        var box = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-6, -5, -7.5)), 12, 5, 3.5);
        var raw = Brep.Boolean(prism, box, BrepBooleanOperation.Union, Tolerance);
        var record = BrepConverter.ToRecordWithRadialUses(raw);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var stock = BrepConverter.ToKernel(record, validateTopology: true);
        if (!stock.IsManifoldSolid || stock.GetMaterialCensus() != (1, 0) ||
            !stock.CheckBrep(BrepValidationLevel.Full).IsValid || !stock.CheckOutwardSolid().IsOutward)
            throw new InvalidOperationException("The native D-prism stock must be a valid outward solid.");
        var closest = stock.ClosestEdgeTo(new Point3d(0, 0, 12.5));
        guide = closest is { Edge: { } edge, Distance: <= Tolerance } ? edge :
            throw new InvalidOperationException("The native guide runs along the top of the front D cap.");
        return stock;
    }

    private static BrepTrim Trim(Brep body, BrepEdgeUseReference use) =>
        body.GetLoop(body.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);

    private static Brep ReverseGuideClock(Brep body, BrepEdgeId guide)
    {
        var edges = body.Edges.ToArray();
        var old = edges[guide.Index];
        if (old.Curve is not BSplineCurve curve)
            throw new InvalidOperationException("The original circular guide must have a rational spline clock.");
        edges[guide.Index] = old with { Curve = curve.Reverse(), StartVertex = old.EndVertex, EndVertex = old.StartVertex };
        var loops = body.Loops.ToArray();
        var uses = body.GetRadialEdgeUses(guide).ToArray();
        foreach (var use in uses)
        {
            var id = body.GetFace(use.Face).Loops[use.LoopIndex];
            var loop = loops[id.Index];
            var trims = Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
            var trim = trims[use.TrimIndex];
            var form = BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, old.Interval) ??
                throw new InvalidOperationException("Both guide trims must keep their original chart.");
            trims[use.TrimIndex] = trim with { IsReversed = !trim.IsReversed, ParameterCurve = form.Reverse() };
            loops[id.Index] = new(trims);
        }
        var radial = Enumerable.Range(0, edges.Length).Select(body.GetAuthoredRadialUses).ToArray();
        radial[guide.Index] = Array.ConvertAll(uses, use => use with { IsUpper = !use.IsUpper });
        var reordered = new Brep(body.Vertices.ToArray(), edges, loops, body.Faces.ToArray(), body.Shells.ToArray(),
            body.Regions.ToArray(), radial, tolerance: body.Tolerance);
        var record = BrepConverter.ToRecordWithRadialUses(reordered);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(record, validateTopology: true);
    }

    private static bool IsMaterial(Brep body, Point3d point) =>
        body.ClassifyPoint(point, includeBoundary: false).Region is { } id ? !body.GetRegion(id).IsVoid :
            throw new InvalidOperationException("The point must resolve either solid or exterior material.");

    private static async Task Near(Point3d first, Point3d second) =>
        await Assert.That(first.OffsetFrom(second).Length).IsLessThanOrEqualTo(Tolerance);
}
