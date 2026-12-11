// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the placed post-foot clearance and shifted floor trim in solidcore-ops/tests/blend.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class PostFootPlacedSeparateEndTests
{
    private const double Tolerance = 5e-7;

    [Test]
    [Arguments(2d, false)]
    [Arguments(4.2d, true)]
    public async Task Should_round_the_two_original_rotated_post_foot_arms(double radius, bool reverse)
    {
        var (input, body, first, second) = ReadStock(radius, obstructed: false);
        var before = JsonSerializer.Serialize(input);
        if (reverse)
            (first, second) = (second, first);
        var geometry = await Prepare(body, first, second);
        await Assert.That(body.TryCertifyPostFootPlacedEndCorridor(geometry, Tolerance, default, out var corridor)).IsTrue();
        if (corridor is null)
            throw new InvalidOperationException("Both original rotated terminal faces must be certified.");
        await CheckFarCap(body, geometry.First, corridor.First);
        await CheckFarCap(body, geometry.Second, corridor.Second);

        await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(input, [first, second], out var rounded,
            out var newFaces, out var refusal)).IsTrue();
        await Assert.That(refusal).IsNull();
        if (rounded is null)
            throw new InvalidOperationException("The ordinary selected-round entry must return the rotated result.");
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
        await Assert.That(newFaces.SequenceEqual([new BrepFaceId(body.Faces.Length), new BrepFaceId(body.Faces.Length + 1)])).IsTrue();
        rounded.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(rounded, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await CheckGuide(geometry.First.Guide, newFaces[0]);
        await CheckGuide(geometry.Second.Guide, newFaces[1]);
        await CheckVolume(result, radius);

        async Task CheckGuide(BrepEdgeId guide, BrepFaceId added)
        {
            var edge = body.GetEdge(guide);
            var direction = edge.Curve.Evaluate(edge.Interval.Max).OffsetFrom(edge.Curve.Evaluate(edge.Interval.Min));
            var cylinder = result.GetFace(added).SurfaceLabel as CylinderFaceLabel ??
                throw new InvalidOperationException("Each original guide must produce its own rotated cylinder.");
            await Assert.That(cylinder.Radius).IsEqualTo(radius);
            await Assert.That(Math.Abs(cylinder.Frame.ZAxis.Dot(direction)) / direction.Length).IsEqualTo(1d).Within(1e-13);
        }
    }

    [Test]
    [Arguments("obstructed")]
    [Arguments("first-floor-end")]
    [Arguments("both-floor-ends")]
    [Arguments("floor-end-rounded-inverse")]
    [Arguments("both-floor-ends-rounded-inverse")]
    [Arguments("joined-floor-start")]
    [Arguments("joined-floor-end")]
    public async Task Should_refuse_an_obstacle_or_shifted_original_floor_trim_in_the_rotated_sweep(string change)
    {
        var obstructed = change == "obstructed";
        var roundedInverse = change is "floor-end-rounded-inverse" or "both-floor-ends-rounded-inverse";
        var (input, body, first, second) = ReadStock(4.2, obstructed, roundedInverse ? .5 : Math.PI / 6);
        if (!obstructed)
        {
            var clear = await Prepare(body, first, second);
            await Assert.That(body.TryCertifyPostFootPlacedEndCorridor(clear, Tolerance, default, out _)).IsTrue();
            if (roundedInverse)
            {
                var edge = body.GetEdge(second.Edge);
                var capEnd = edge.StartVertex == clear.Corner ? edge.EndVertex : edge.StartVertex;
                var far = body.GetVertex(capEnd ?? throw new InvalidOperationException("The original guide has a distinct far endpoint.")).Point;
                var floor = body.GetFace(clear.Second.Floor).Plane ?? throw new InvalidOperationException("The floor retains its original chart.");
                var wall = body.GetFace(clear.Second.Wall).Plane ?? throw new InvalidOperationException("The wall retains its original chart.");
                await Assert.That(floor.GetParameters(far).Y).IsEqualTo(Math.BitIncrement(10));
                await Assert.That(floor.GetParameters(wall.Origin).Y).IsEqualTo(Math.BitIncrement(10));
            }
            input = change is "joined-floor-start" or "joined-floor-end"
                ? ShiftJoinedFloorTrim(input, clear.Second.Floor, second.Edge, atEnd: change == "joined-floor-end")
                : ShiftOriginalFloorTrim(input, clear.Second.Floor, second.Edge,
                    change is "both-floor-ends" or "both-floor-ends-rounded-inverse");
            input.ValidateTopology(requireMatchingTrimParameters: true);
            body = BrepConverter.ToKernel(input, validateTopology: true);
        }
        var before = JsonSerializer.Serialize(input);
        var geometry = await Prepare(body, first, second);
        await Assert.That(body.TryCertifyPostFootPlacedEndCorridor(geometry, Tolerance, default, out var area)).IsFalse();
        await Assert.That(area).IsNull();
        await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(input, [first, second], out var rounded,
            out var newFaces, out _)).IsFalse();
        await Assert.That(rounded).IsNull();
        await Assert.That(newFaces.Length).IsEqualTo(0);
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
    }

    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    public async Task Should_report_a_usable_rotated_radius_only_with_a_clear_retry(bool obstructed, bool reverse)
    {
        var (input, source, first, second) = ReadStock(6, obstructed);
        var before = JsonSerializer.Serialize(input);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(source.CheckOutwardSolid().IsOutward).IsTrue();
        if (reverse)
            (first, second) = (second, first);
        await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(input, [first, second], out var failed,
            out var absent, out var refusal)).IsFalse();
        await Assert.That(failed).IsNull();
        await Assert.That(absent.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
        if (obstructed)
        {
            await Assert.That(refusal is BrepSelectedRoundRefusal.SeparateEndRailLeavesFace).IsFalse();
            return;
        }

        if (refusal is not BrepSelectedRoundRefusal.SeparateEndRailLeavesFace fit)
            throw new InvalidOperationException("The rotated original opening must report a proved smaller radius.");
        await Assert.That(fit.FitRadius > 4.2 && fit.FitRadius <= 5).IsTrue();
        var limiting = first.Edge.Index < second.Edge.Index ? first.Edge : second.Edge;
        var edge = source.GetEdge(limiting);
        var midpoint = edge.Curve.Evaluate(edge.Interval.Midpoint);
        await Assert.That(fit.Edge).IsEqualTo(limiting);
        await Assert.That(fit.EdgeMidpoint).IsEqualTo(new Coordinate3(midpoint.X, midpoint.Y, midpoint.Z));
        BrepEdgeRound[] retry = [new(first.Edge, fit.FitRadius), new(second.Edge, fit.FitRadius)];
        await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(input, retry, out var rounded,
            out var added, out var retryRefusal)).IsTrue();
        await Assert.That(retryRefusal).IsNull();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
        if (rounded is null)
            throw new InvalidOperationException("The reported radius must build on the identical record.");
        var exchanged = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(rounded)) ??
            throw new InvalidOperationException("The exact retry result must survive portable exchange.");
        exchanged.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(exchanged, validateTopology: true);
        await Assert.That(added.SequenceEqual([new BrepFaceId(source.Faces.Length), new BrepFaceId(source.Faces.Length + 1)])).IsTrue();
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length, result.Loops.Length)).IsEqualTo((15, 40, 26, 16));
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(added.All(id => result.GetFace(id).SurfaceLabel is CylinderFaceLabel label && label.Radius == fit.FitRadius)).IsTrue();
        await CheckVolume(result, fit.FitRadius);
    }

    private static async Task CheckVolume(Brep body, double radius)
    {
        var expected = 12900 + 20 * (1 - Math.PI / 4) * radius * radius;
        await Assert.That(Math.Abs(body.GetVolume(1e-8) / expected - 1)).IsLessThan(1e-9);
    }

    private static async Task<Brep.PostFootSeparateEnds> Prepare(Brep body, BrepEdgeRound first, BrepEdgeRound second)
    {
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.TryPreparePostFootSeparateEnds(first, second, Tolerance, default, out var geometry)).IsTrue();
        return geometry ?? throw new InvalidOperationException("The two selected guides must keep their original support roles.");
    }

    private static async Task CheckFarCap(Brep body, Brep.PostFootSeparateEnd end, Brep.PostFootFarCap cap)
    {
        var plane = body.GetFace(cap.Face).Plane ?? throw new InvalidOperationException("The original far cap must remain planar.");
        await Assert.That(Math.Abs(plane.Normal.X) > .1 && Math.Abs(plane.Normal.Y) > .1).IsTrue();
        await Assert.That(body.GetFaceEdgeIds(cap.Face).Contains(cap.FloorStop) && body.GetFaceEdgeIds(cap.Face).Contains(cap.WallStop)).IsTrue();
        await Assert.That(body.GetFaceEdgeIds(end.Floor).Contains(cap.FloorStop) && body.GetFaceEdgeIds(end.Wall).Contains(cap.WallStop)).IsTrue();
        var surface = end.Patch.Surface;
        var rib = surface.CreateIsoCurveAtU(surface.ActiveSurfaceBounds.U.Max);
        await Assert.That(rib.TryBoundLiftGap(cap.Parameters, plane.CreatePatch(cap.Domain), out var gap,
            resolution: Tolerance / 16, sufficientBound: Tolerance) && gap <= Tolerance).IsTrue();
    }

    private static (BrepRecord Input, Brep Body, BrepEdgeRound First, BrepEdgeRound Second) ReadStock(double radius, bool obstructed,
        double angle = Math.PI / 6)
    {
        var post = Brep.Boolean(Box(default, 50, 50, 4), Box(new(0, 0, 4), 10, 10, 30), BrepBooleanOperation.Union);
        var raw = Brep.Boolean(post, Box(new(10, 10, -1), 5, 5, 6), BrepBooleanOperation.Difference);
        if (obstructed)
            raw = Brep.Boolean(raw, Box(new(10.5, 4, 4), 1, 2, 2), BrepBooleanOperation.Union);
        var rotation = Transform3d.CreateAxisRotation(default, new(0, 0, 1), angle);
        var record = BrepConverter.ToRecordWithRadialUses(raw.Transform(rotation));
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        return (record, body, new(Pick(new(10, 5, 4)), radius), new(Pick(new(5, 10, 4)), radius));

        BrepEdgeId Pick(Point3d before) => body.ClosestEdgeTo(rotation.Transform(before))?.Edge ??
            throw new InvalidOperationException("The two guides must be selectable in world coordinates.");

        static Brep Box(Vector3d origin, double x, double y, double z) =>
            BrepPrimitives.CreateBox(Frame3d.Identity.Translate(origin), x, y, z);
    }

    private static BrepRecord ShiftOriginalFloorTrim(BrepRecord input, BrepFaceId face, BrepEdgeId guide, bool both)
    {
        var loopId = input.Faces[face.Index].Loops.Single();
        var loop = input.Loops[loopId];
        var index = Enumerable.Range(0, loop.Trims.Length).Single(i => loop.Trims[i].Edge == guide.Index);
        var selected = loop.Trims[index];
        if (selected.ParameterCurve is not SegmentRecord uv || uv.Start.Y != 10 || uv.End.Y != 10 ||
            Math.Min(uv.Start.X, uv.End.X) != 0 || Math.Max(uv.Start.X, uv.End.X) != 10)
            throw new InvalidOperationException("The native placed stock uses the floor guide at authored v = 10.");
        var changed = loop.Trims.SetItem(index, selected with { ParameterCurve = uv with { Start = Shift(uv.Start), End = Shift(uv.End) } });
        return input with { Loops = input.Loops.SetItem(loopId, loop with { Trims = changed }) };

        Coordinate3 Shift(Coordinate3 point) => both || point.X == 0 ? point with { Y = Math.BitIncrement(point.Y) } : point;
    }

    private static BrepRecord ShiftJoinedFloorTrim(BrepRecord input, BrepFaceId face, BrepEdgeId guide, bool atEnd)
    {
        var loopId = input.Faces[face.Index].Loops.Single();
        var loop = input.Loops[loopId];
        var count = loop.Trims.Length;
        var found = Enumerable.Range(0, count).Single(i => loop.Trims[i].Edge == guide.Index);
        var offset = (found + (atEnd ? 1 : 0)) % count;
        var slot = atEnd ? count - 1 : 0;
        var previous = (slot + count - 1) % count;
        var next = (slot + 1) % count;
        var trims = loop.Trims.Skip(offset).Concat(loop.Trims.Take(offset)).ToArray();
        trims[slot] = Move(trims[slot], start: true, end: true);
        trims[previous] = Move(trims[previous], start: trims[previous].IsReversed, end: !trims[previous].IsReversed);
        trims[next] = Move(trims[next], start: !trims[next].IsReversed, end: trims[next].IsReversed);
        return input with
        {
            Loops = input.Loops.SetItem(loopId, loop with { Trims = [.. trims] }),
            Edges = [.. input.Edges.Select(edge => edge.Uses is { } uses && uses.Any(use => use.Face == face.Index)
                ? edge with { Uses = [.. uses.Select(use => use.Face == face.Index
                    ? use with { TrimIndex = (use.TrimIndex + count - offset) % count } : use)] }
                : edge)],
        };

        static TrimRecord Move(TrimRecord trim, bool start, bool end)
        {
            if (trim.ParameterCurve is not SegmentRecord segment)
                throw new InvalidOperationException("The floor connections are affine over their original parameter windows.");
            var clock = trim.ParameterInterval ?? new TrimIntervalRecord(0, 1);
            var line = new LineSegment3d(new(segment.Start.X, segment.Start.Y, segment.Start.Z),
                new(segment.End.X, segment.End.Y, segment.End.Z));
            var a = ReadControl(line.Evaluate(clock.Start), start);
            var b = ReadControl(line.Evaluate(clock.End), end);
            return clock is { Start: 0, End: 1 }
                ? trim with { ParameterCurve = new SegmentRecord(a, b) }
                : trim with { ParameterCurve = new SplineCurveRecord(1, [a, b], [clock.Start, clock.Start, clock.End, clock.End], []) };
        }

        static Coordinate3 ReadControl(Point3d uv, bool move)
        {
            if (move && uv.Y != 10)
                throw new InvalidOperationException("Only the original shared floor attachment may move.");
            return new(uv.X, move ? 10 + 1e-8 : uv.Y, uv.Z);
        }
    }
}
