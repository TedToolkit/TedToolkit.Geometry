// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays tests/round_end_past_side_edge.rs on the normal single-edge round entry.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativePlanarStepEndOverflowTests
{
    private const double Tolerance = 1e-8;

    [Test]
    [Arguments(0d, 1.5d)]
    [Arguments(0d, 2.5d)]
    [Arguments(0d, 3d)]
    [Arguments(0d, 4d)]
    [Arguments(0d, 6d)]
    [Arguments(1d, 1.5d)]
    [Arguments(1d, 3d)]
    public async Task Should_cut_the_round_at_the_original_step_plane(double shear, double radius)
    {
        var source = ReadStock(shear);
        var retimed = shear == 1 && radius == 3;
        if (retimed)
            source = RetimeFarRoofEdge(source);
        var sourceRecord = BrepConverter.ToRecordWithRadialUses(source);
        sourceRecord.ValidateTopology(requireMatchingTrimParameters: true);
        var snapshot = JsonSerializer.Serialize(sourceRecord);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(source.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(source.GetVolume(1e-9)).IsEqualTo(8_800d).Within(1e-8);

        var accepted = ExactRoundBuilder.TryInsertOpenRound(source, PickGuide(source), radius, out var rounded, out var roundId, Tolerance);
        await Assert.That(accepted).IsTrue();
        if (rounded is null)
            throw new InvalidOperationException("The round must end at the retained riser plane.");
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(snapshot);
        var portable = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(rounded))) ??
            throw new InvalidOperationException("The resulting round must retain its portable edge and trim clocks.");
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(portable, validateTopology: true);
        var full = result.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(result.GetVolume(1e-9)).IsEqualTo(8_800 - 20 * radius * radius * (1 - Math.PI / 4)).Within(2e-6);

        var face = result.GetFace(roundId);
        var label = face.SurfaceLabel as CylinderFaceLabel ?? throw new InvalidOperationException("The round must have one analytic cylinder.");
        await Assert.That(label.Radius).IsEqualTo(radius);
        await Assert.That(face.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(label.Frame, label.Radius))).IsTrue();
        var boundary = result.GetFaceEdgeIds(roundId);
        var inspected = radius < 2 ? boundary : Enumerable.Range(0, result.Edges.Length).Select(i => new BrepEdgeId(i)).ToArray();
        foreach (var id in inspected)
        {
            await Assert.That(result.GetRadialEdgeUses(id).Length).IsEqualTo(2);
            await Assert.That(result.TryBoundEdgeTrimGap(id, Tolerance, out var bound) && bound <= Tolerance).IsTrue();
        }

        var firstRail = new Point3d(shear * radius, 0, 12 - radius);
        var lastRail = new Point3d(20 + shear * radius, 0, 12 - radius);
        await Assert.That(boundary.Count(id => Joins(result, id, firstRail, lastRail))).IsEqualTo(1);
        if (radius < 2)
        {
            await Assert.That(boundary.Length).IsEqualTo(4);
            return;
        }

        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((10, 23, 15));
        await Assert.That(boundary.Length).IsEqualTo(5);
        var lip = new Point3d(20 + 2 * shear, radius - Math.Sqrt(4 * (radius - 1)), 10);
        var lowerRib = boundary.Single(id => Joins(result, id, lastRail, lip));
        var upperRib = boundary.Single(id => Joins(result, id, lip, new(20, radius, 12)));
        var lowerOwner = ReadOtherOwner(lowerRib);
        var upperOwner = ReadOtherOwner(upperRib);
        await Assert.That(lowerOwner != upperOwner).IsTrue();
        foreach (var id in new[] { lowerOwner, upperOwner })
        {
            var plane = result.GetFace(id).Plane ?? throw new InvalidOperationException("The riser pieces must use the actual terminal plane.");
            await Assert.That(Math.Abs(plane.Origin.X + shear * plane.Origin.Z - (20 + 12 * shear))).IsLessThanOrEqualTo(Tolerance);
            await Assert.That(Math.Abs(plane.AxisU.X + shear * plane.AxisU.Z)).IsLessThanOrEqualTo(Tolerance);
            await Assert.That(Math.Abs(plane.AxisV.X + shear * plane.AxisV.Z)).IsLessThanOrEqualTo(Tolerance);
        }

        var farRoof = FindEdge(source, new(0, 0, 12), new(0, 20, 12));
        if (retimed)
            await Assert.That(source.GetEdge(farRoof).Interval).IsEqualTo(new ParameterInterval(3, 11));
        await CheckClippedClock(source, result, farRoof, new(0, 0, 12), new(0, radius, 12));
        await CheckClippedClock(source, result, FindEdge(source, new(20, 0, 12), new(20, 20, 12)),
            new(20, 0, 12), new(20, radius, 12));
        await CheckClippedClock(source, result, FindEdge(source, new(0, 0, 12), new(12 * shear, 0, 0)),
            new(0, 0, 12), firstRail);
        var lipStart = new Point3d(20 + 2 * shear, 0, 10);
        await CheckClippedClock(source, result, FindEdge(source, lipStart, new(20 + 2 * shear, 20, 10)), lipStart, lip);

        BrepFaceId ReadOtherOwner(BrepEdgeId id) => result.GetRadialEdgeUses(id).ToArray().Single(use => use.Face != roundId).Face;
    }

    [Test]
    [Arguments(0d, 2.5d)]
    [Arguments(0d, 3d)]
    [Arguments(0d, 4d)]
    [Arguments(0d, 6d)]
    [Arguments(1d, 3d)]
    public async Task Should_publish_the_selected_step_overflow_round_without_replacing_the_source(double shear, double radius)
    {
        var source = ReadStock(shear);
        var stock = BrepConverter.ToRecordWithRadialUses(source);
        var snapshot = JsonSerializer.Serialize(stock);
        var selected = new BrepEdgeRound(PickGuide(source), radius);
        var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(stock, [selected], out var made, out var faces, out var refusal);
        await Assert.That(accepted).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(faces.SequenceEqual([new BrepFaceId(stock.Faces.Length)])).IsTrue();
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(snapshot);
        if (made is null)
            throw new InvalidOperationException("The step-end round must publish one portable result.");

        var record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(made)) ??
            throw new InvalidOperationException("The original trim clocks must survive portable exchange.");
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(record, validateTopology: true);
        var full = result.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((10, 23, 15));
        await Assert.That(result.GetVolume(1e-9)).IsEqualTo(8_800 - 20 * radius * radius * (1 - Math.PI / 4)).Within(2e-6);

        var band = faces[0];
        var cylinder = result.GetFace(band).SurfaceLabel as CylinderFaceLabel ??
            throw new InvalidOperationException("The returned face must be the analytic cylinder in final order.");
        await Assert.That(cylinder.Radius).IsEqualTo(radius);
        var boundary = result.GetFaceEdgeIds(band);
        await Assert.That(boundary.Length).IsEqualTo(5);
        var frontContact = new Point3d(20 + shear * radius, 0, 12 - radius);
        var lip = new Point3d(20 + 2 * shear, radius - Math.Sqrt(4 * (radius - 1)), 10);
        var lower = boundary.Single(id => Joins(result, id, frontContact, lip));
        var upper = boundary.Single(id => Joins(result, id, lip, new(20, radius, 12)));
        var lowerOwner = result.GetRadialEdgeUses(lower).ToArray().Single(use => use.Face != band).Face;
        var upperOwner = result.GetRadialEdgeUses(upper).ToArray().Single(use => use.Face != band).Face;
        await Assert.That(lowerOwner.Index).IsEqualTo(stock.Faces.Length + 1);
        await Assert.That(upperOwner.Index).IsLessThan(stock.Faces.Length);
        var heldPlane = result.GetFace(upperOwner).Plane ?? throw new InvalidOperationException("The original riser must keep its plane.");
        var overflowPlane = result.GetFace(lowerOwner).Plane ?? throw new InvalidOperationException("The extended riser must use the held chart.");
        await Assert.That((overflowPlane.Origin, overflowPlane.AxisU, overflowPlane.AxisV))
            .IsEqualTo((heldPlane.Origin, heldPlane.AxisU, heldPlane.AxisV));
        foreach (var edge in boundary)
            await Assert.That(result.TryBoundEdgeTrimGap(edge, Tolerance, out var gap) && gap <= Tolerance).IsTrue();
    }

    [Test]
    [Arguments(0d)]
    [Arguments(1d)]
    public async Task Should_publish_a_fitting_step_round_on_both_original_terminal_planes(double shear)
    {
        const double radius = 1.5;
        var source = ReadStock(shear);
        if (shear != 0)
            source = RetimeFarRoofEdge(source);
        var stock = BrepConverter.ToRecordWithRadialUses(source);
        stock.ValidateTopology(requireMatchingTrimParameters: true);
        var snapshot = JsonSerializer.Serialize(stock);
        var selected = new BrepEdgeRound(PickGuide(source), radius);
        var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(stock, [selected], out var made, out var faces, out var refusal);
        await Assert.That(accepted).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(snapshot);
        await Assert.That(faces.SequenceEqual([new BrepFaceId(stock.Faces.Length)])).IsTrue();
        if (made is null)
            throw new InvalidOperationException("A fitting round must retain both original terminal owners.");

        var portable = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(made)) ??
            throw new InvalidOperationException("The original edge and trim intervals must survive portable exchange.");
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(portable, validateTopology: true);
        var full = result.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((9, 21, 14));
        await Assert.That(result.GetVolume(1e-9)).IsEqualTo(8_800 - 20 * radius * radius * (1 - Math.PI / 4)).Within(2e-6);

        var cylinder = result.GetFace(faces[0]).SurfaceLabel as CylinderFaceLabel ??
            throw new InvalidOperationException("The single new face must keep the exact round cylinder.");
        await Assert.That(cylinder.Radius).IsEqualTo(radius);
        var boundary = result.GetFaceEdgeIds(faces[0]);
        await Assert.That(boundary.Length).IsEqualTo(4);
        var firstFront = new Point3d(shear * radius, 0, 12 - radius);
        var lastFront = new Point3d(20 + shear * radius, 0, 12 - radius);
        var firstRoof = new Point3d(0, radius, 12);
        var lastRoof = new Point3d(20, radius, 12);
        await Assert.That(boundary.Count(id => Joins(result, id, firstFront, lastFront))).IsEqualTo(1);
        await Assert.That(boundary.Count(id => Joins(result, id, firstRoof, lastRoof))).IsEqualTo(1);
        await CheckTerminal(firstFront, firstRoof, shear * 12);
        await CheckTerminal(lastFront, lastRoof, 20 + shear * 12);
        foreach (var id in boundary)
            await Assert.That(result.TryBoundEdgeTrimGap(id, Tolerance, out var gap) && gap <= Tolerance).IsTrue();

        var farRoof = FindEdge(source, new(0, 0, 12), new(0, 20, 12));
        if (shear != 0)
            await Assert.That(source.GetEdge(farRoof).Interval).IsEqualTo(new ParameterInterval(3, 11));
        await CheckClippedClock(source, result, farRoof, new(0, 0, 12), firstRoof);
        await CheckClippedClock(source, result, FindEdge(source, new(20, 0, 12), new(20, 20, 12)), new(20, 0, 12), lastRoof);
        await CheckClippedClock(source, result, FindEdge(source, new(0, 0, 12), new(12 * shear, 0, 0)), new(0, 0, 12), firstFront);
        await CheckClippedClock(source, result, FindEdge(source, new(20, 0, 12), new(20 + 2 * shear, 0, 10)), new(20, 0, 12), lastFront);

        async Task CheckTerminal(Point3d onFront, Point3d onRoof, double station)
        {
            var rib = boundary.Single(id => Joins(result, id, onFront, onRoof));
            var owner = result.GetRadialEdgeUses(rib).ToArray().Single(use => use.Face != faces[0]).Face;
            await Assert.That(owner.Index).IsLessThan(source.Faces.Length);
            var plane = result.GetFace(owner).Plane ?? throw new InvalidOperationException("The trim must keep a planar chart.");
            var original = source.GetFace(owner).Plane ?? throw new InvalidOperationException("The terminal plane must already exist.");
            await Assert.That((plane.Origin, plane.AxisU, plane.AxisV)).IsEqualTo((original.Origin, original.AxisU, original.AxisV));
            var edge = result.GetEdge(rib);
            for (var i = 0; i <= 4; i++)
            {
                var point = edge.Curve.Evaluate(edge.Interval.Evaluate(i / 4d));
                await Assert.That(point.X + shear * point.Z).IsEqualTo(station).Within(Tolerance);
            }
        }
    }

    [Test]
    [Arguments(0d)]
    [Arguments(1d)]
    public async Task Should_refuse_a_round_that_consumes_the_full_front_wall(double shear)
    {
        var source = ReadStock(shear);
        var stock = BrepConverter.ToRecordWithRadialUses(source);
        var snapshot = JsonSerializer.Serialize(stock);
        var guide = PickGuide(source);
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(source, guide, 13, out var rounded, out _, Tolerance)).IsFalse();
        await Assert.That(rounded).IsNull();
        await Assert.That(BrepOperations.TryRoundSelectedEdges(stock, [new(guide, 13)], out var made, out var faces)).IsFalse();
        await Assert.That(made).IsNull();
        await Assert.That(faces.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(snapshot);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(snapshot);
    }

    [Test]
    public async Task Should_refuse_step_overflow_with_nonparallel_terminal_planes()
    {
        if (!Frame3d.TryCreateOrthonormal(default, new(1, 0, 0), new(0, 0, -1), out var frame))
            throw new InvalidOperationException("The stock requires a vertical profile frame.");
        var front = new PlanarProfileLoop([
            new ProfileLine(new(0, 0), new(40, 0)), new ProfileLine(new(40, 0), new(40, -10)),
            new ProfileLine(new(40, -10), new(20, -10)), new ProfileLine(new(20, -10), new(20, -12)),
            new ProfileLine(new(20, -12), new(-6, -12)), new ProfileLine(new(-6, -12), new(0, 0)),
        ]);
        var body = BrepPrimitives.CreateProfilePrism(new(front), frame, 0, 20);
        var record = BrepConverter.ToRecordWithRadialUses(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var source = BrepConverter.ToKernel(record, validateTopology: true);
        var snapshot = JsonSerializer.Serialize(record);
        await Assert.That((source.Faces.Length, source.Edges.Length, source.Vertices.Length)).IsEqualTo((8, 18, 12));
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(source.CheckOutwardSolid().IsOutward).IsTrue();
        var guide = PickGuide(source);
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(source, guide, 1.5, out _, out _, Tolerance)).IsTrue();
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(source, guide, 3, out var rounded, out _, Tolerance)).IsFalse();
        await Assert.That(rounded).IsNull();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(snapshot);
    }

    private static async Task CheckClippedClock(Brep source, Brep result, BrepEdgeId id, Point3d removed, Point3d contact)
    {
        var original = source.GetEdge(id);
        var held = result.GetEdge(id);
        var a = source.GetVertex(original.StartVertex!.Value).Point;
        var b = source.GetVertex(original.EndVertex!.Value).Point;
        var direction = b.OffsetFrom(a);
        var expected = original.Interval.Evaluate(contact.OffsetFrom(a).Dot(direction) / direction.LengthSquared);
        var editsStart = a.OffsetFrom(removed).Length <= Tolerance;
        await Assert.That(editsStart ? held.Interval.Max : held.Interval.Min)
            .IsEqualTo(editsStart ? original.Interval.Max : original.Interval.Min);
        await Assert.That(editsStart ? held.Interval.Min : held.Interval.Max).IsEqualTo(expected).Within(1e-10);
        await Assert.That(held.Interval.Length < original.Interval.Length).IsTrue();
        for (var i = 0; i <= 4; i++)
        {
            var t = held.Interval.Evaluate(i / 4d);
            var side = i == 4 ? SplineKnotSide.Left : SplineKnotSide.Right;
            await Assert.That(held.Curve.Evaluate(t, side).OffsetFrom(original.Curve.Evaluate(t, side)).Length).IsLessThanOrEqualTo(1e-10);
            foreach (var use in result.GetRadialEdgeUses(id).ToArray())
            {
                var old = source.GetRadialEdgeUses(id).ToArray().Single(value => value.Face == use.Face);
                var originalTrim = ReadTrim(source, old).ParameterCurve;
                var heldTrim = ReadTrim(result, use).ParameterCurve;
                await Assert.That(heldTrim.Evaluate(t, side).OffsetFrom(originalTrim.Evaluate(t, side)).Length).IsLessThanOrEqualTo(1e-10);
            }
        }
    }

    private static Brep RetimeFarRoofEdge(Brep source)
    {
        var id = FindEdge(source, new(0, 0, 12), new(0, 20, 12));
        var original = source.GetEdge(id);
        var newClock = new ParameterInterval(3, 11);
        var edges = source.Edges.ToArray();
        edges[id.Index] = original with { Curve = Retime(original.Curve), Interval = newClock };
        var loops = source.Loops.ToArray();
        foreach (var use in source.GetRadialEdgeUses(id))
        {
            var owner = source.GetFace(use.Face).Loops[use.LoopIndex];
            var originalLoop = loops[owner.Index];
            var trims = Enumerable.Range(0, originalLoop.TrimCount).Select(originalLoop.GetTrim).ToArray();
            trims[use.TrimIndex] = trims[use.TrimIndex] with { ParameterCurve = Retime(trims[use.TrimIndex].ParameterCurve) };
            loops[owner.Index] = new(trims);
        }
        var radial = Enumerable.Range(0, edges.Length).Select(source.GetAuthoredRadialUses).ToArray();
        return new(source.Vertices.ToArray(), edges, loops, source.Faces.ToArray(), source.Shells.ToArray(),
            source.Regions.ToArray(), radial, tolerance: source.Tolerance);

        BSplineCurve Retime(ICurve3d curve) => (BrepCurveGeometry.ReadExactAffineSpline(curve, original.Interval) ??
            throw new InvalidOperationException("The held roof edge needs an exact affine carrier and trims.")).Reparameterize(newClock);
    }

    private static Brep ReadStock(double shear)
    {
        var frame = Frame3d.Identity;
        var baseBlock = BrepPrimitives.CreateBox(frame, 40, 20, 10);
        var topBlock = BrepPrimitives.CreateBox(frame.Translate(new(0, 0, 10)), 20, 20, 2);
        var source = Brep.Boolean(baseBlock, topBlock, BrepBooleanOperation.Union);
        if (shear != 0)
            source = source.Transform(new(new(12 * shear, 0, 0), new(1, 0, 0), new(0, 1, 0), new(-shear, 0, 1)));
        var portable = BrepConverter.ToRecordWithRadialUses(source);
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(portable, validateTopology: true);
    }

    private static BrepEdgeId PickGuide(Brep source) => source.ClosestEdgeTo(new(10, 0, 12)) is { Edge: { } edge, Distance: <= Tolerance }
        ? edge : throw new InvalidOperationException("The native top-front edge was not found.");

    private static BrepEdgeId FindEdge(Brep body, Point3d first, Point3d last) => Enumerable.Range(0, body.Edges.Length)
        .Select(i => new BrepEdgeId(i)).Single(id => Joins(body, id, first, last));

    private static BrepTrim ReadTrim(Brep body, BrepEdgeUseReference use) =>
        body.GetLoop(body.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);

    private static bool Joins(Brep body, BrepEdgeId id, Point3d a, Point3d b)
    {
        var edge = body.GetEdge(id);
        var start = body.GetVertex(edge.StartVertex!.Value).Point;
        var end = body.GetVertex(edge.EndVertex!.Value).Point;
        return (Close(start, a) && Close(end, b)) || (Close(start, b) && Close(end, a));

        static bool Close(Point3d first, Point3d second) => first.OffsetFrom(second).Length <= Tolerance;
    }
}
