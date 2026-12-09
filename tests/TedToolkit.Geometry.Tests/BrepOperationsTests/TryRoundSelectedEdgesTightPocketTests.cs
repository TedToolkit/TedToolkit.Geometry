// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays #17346 and 17346-pocket-floor-round-r5-over-r2-corners.json from the pinned SolidCore tests.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TryRoundSelectedEdgesTightPocketTests
{
    /// <summary>Closes the complete open pocket floor with two tight patches and six shared G1 seams.</summary>
    [Test]
    [Arguments(2.5)]
    [Arguments(4d)]
    [Arguments(5d)]
    [Arguments(8d)]
    public async Task Should_round_the_complete_floor_over_two_tighter_concave_corners(double radius)
    {
        var (record, source, floor) = CreatePocket();
        var input = JsonSerializer.Serialize(record);
        var stockFull = source.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(stockFull.IsValid).IsTrue().Because(string.Join(" | ", stockFull.Findings));
        await Assert.That((source.Faces.Length, source.Edges.Length, source.Vertices.Length)).IsEqualTo((12, 30, 20));

        if (!BrepOperations.TryRoundSelectedEdges(record, Picks(floor, radius), out var rounded, out var added))
            throw new InvalidOperationException("The complete concave pocket floor was refused.");
        rounded.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(rounded, validateTopology: true);
        var full = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((17, 39, 24));
        await Assert.That(added.Length).IsEqualTo(5);
        await Assert.That(added.Count(id => rounded.Faces[id.Index].SurfaceLabel is CylinderSurfaceRecord cylinder && cylinder.Radius == radius))
            .IsEqualTo(3);
        var patches = added.Where(id => rounded.Faces[id.Index].Surface is { DegreeU: 2, DegreeV: 2, Weights.Length: 9 }).ToHashSet();
        await Assert.That(patches.Count).IsEqualTo(2);

        var retained = rounded.Faces.Select(face => face.SurfaceLabel).OfType<CylinderSurfaceRecord>().Where(cylinder => cylinder.Radius == 2);
        await Assert.That(record.Faces.Select(face => face.SurfaceLabel).OfType<CylinderSurfaceRecord>().ToHashSet().SetEquals(retained))
            .IsTrue();
        await CheckRetainedEdgeProperties(record, source, rounded, body, radius);

        var volume = 14080 - 20 * Math.PI + (40 - 4 * radius) * (1 - Math.PI / 4) * radius * radius +
            2 * (radius / 3) * (radius * radius - 4 * (1 - Math.PI / 4));
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(volume).Within(1e-9 * volume);
        await VerifySixCornerSeams(body, patches, radius);
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(input);
    }

    /// <summary>Refuses an isolated curved floor edge and a radius that consumes the pocket walls.</summary>
    [Test]
    public async Task Should_refuse_a_partial_chain_or_a_radius_past_the_available_room()
    {
        var (record, source, floor) = CreatePocket();
        var input = JsonSerializer.Serialize(record);
        var arc = floor.First(id =>
        {
            var edge = source.GetEdge(id);
            return At(edge, .5).OffsetFrom(At(edge, 0).Midpoint(At(edge, 1))).Length > 1e-8;
        });
        await Assert.That(BrepOperations.TryRoundSelectedEdges(record, [new(arc, 5)], out var partial, out var firstFaces)).IsFalse();
        await Assert.That(partial).IsNull();
        await Assert.That(firstFaces.IsEmpty).IsTrue();
        await Assert.That(BrepOperations.TryRoundSelectedEdges(record, Picks(floor, 11), out var oversized, out var lastFaces)).IsFalse();
        await Assert.That(oversized).IsNull();
        await Assert.That(lastFaces.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(input);
    }

    /// <summary>Refuses an unchanged roof arc whose spatial and UV clocks were authored on a different interval.</summary>
    [Test]
    public async Task Should_refuse_a_retained_roof_arc_with_a_retimed_authored_clock()
    {
        var (record, source, floor) = CreatePocket();
        var top = FindEdge(source, new(10, 8, 20), new(12, 10, 20));
        var edge = record.Edges[top.Index];
        await Assert.That(edge.CurveLabel is CircleRecord).IsTrue();
        var retimedEdge = edge with { Curve = Retimed(edge.Curve), Start = 2, End = 5 };
        var changed = record with
        {
            Edges = record.Edges.SetItem(top.Index, retimedEdge),
            Loops = [.. record.Loops.Select(loop => loop with
            {
                Trims = [.. loop.Trims.Select(trim => trim.Edge == top.Index ? trim with
                {
                    ParameterCurve = Retimed(trim.ParameterCurve),
                    ParameterInterval = trim.ParameterInterval is { } range ? new(Retime(range.Start), Retime(range.End)) : null,
                } : trim)],
            })],
        };
        changed.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(changed, validateTopology: true);
        var qualified = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(qualified.IsValid).IsTrue().Because(string.Join(" | ", qualified.Findings));
        await Assert.That(body.GetRadialEdgeUses(top).Length).IsEqualTo(2);
        await Assert.That(body.GetEdge(top).Interval).IsEqualTo(new ParameterInterval(2, 5));
        await Assert.That(body.TryBoundEdgeTrimGap(top, 1e-8, out _)).IsTrue();
        await Assert.That(BrepOperations.TryRoundSelectedEdges(changed, Picks(floor, 5), out var result, out var made)).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(made.IsEmpty).IsTrue();

        static double Retime(double value) => 2 + 3 * value;
        static CurveRecord Retimed(CurveRecord curve) => curve switch
        {
            SplineCurveRecord spline => spline with { Knots = [.. spline.Knots.Select(Retime)] },
            SplineCurve2dRecord spline => spline with { Knots = [.. spline.Knots.Select(Retime)] },
            HomogeneousSplineCurve2dRecord spline => spline with { Knots = [.. spline.Knots.Select(Retime)] },
            HomogeneousSplineCurveRecord spline => spline with { Knots = [.. spline.Knots.Select(Retime)] },
            SegmentRecord segment => new SplineCurveRecord(1, [segment.Start, segment.End], [2, 2, 5, 5], []),
            _ => throw new InvalidOperationException("The roof arc does not have a spline or line clock to retime."),
        };
    }

    /// <summary>Refuses a toleranced roof arc whose authored circle cannot label the rebuilt canonical edge.</summary>
    [Test]
    public async Task Should_refuse_a_retained_circle_whose_plane_would_move_during_reconstruction()
    {
        var (source, original, floor) = CreatePocket();
        var top = FindEdge(original, new(10, 8, 20), new(12, 10, 20));
        var held = source.Edges[top.Index];
        if (held is not { Curve: SplineCurveRecord spline, CurveLabel: CircleRecord circle })
            throw new InvalidOperationException("The qualified roof arc requires its authored spline and circle.");

        const double shift = 1e-12;
        var moved = held with
        {
            Curve = spline with { Controls = [.. spline.Controls.Select(point => point with { Z = point.Z + shift })] },
            CurveLabel = circle with { Center = circle.Center with { Z = circle.Center.Z + shift } },
        };
        var edited = source with { Edges = source.Edges.SetItem(top.Index, moved) };
        edited.ValidateTopology(requireMatchingTrimParameters: true);
        var qualified = BrepConverter.ToKernel(edited, validateTopology: true);
        var full = qualified.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));

        var unchanged = original.GetEdge(top);
        var shifted = qualified.GetEdge(top);
        if (shifted.CurveLabel is not Circle3d carried)
            throw new InvalidOperationException("The toleranced roof arc must retain its converted circle label.");
        var origin = original.Vertices[0].Point;
        var extent = original.Vertices.ToArray().Max(vertex =>
            Math.Max(vertex.Point.MaximumMagnitude, vertex.Point.OffsetFrom(origin).MaximumMagnitude));
        var proofLimit = 8 * CertifiedGeometry.Gamma(512) * extent;
        await Assert.That(shifted.Curve.TryBoundCorrespondenceGap(shifted.Interval, unchanged.Curve, unchanged.Interval, out var gap))
            .IsTrue();
        await Assert.That(gap).IsLessThan(proofLimit);
        await Assert.That(qualified.TryBoundEdgeTrimGap(top, proofLimit, out _)).IsTrue();
        await Assert.That(HomogeneousBSplineCurve.MatchesConic(shifted.Curve, carried.Frame, carried.Radius, carried.Radius)).IsTrue();
        await Assert.That(HomogeneousBSplineCurve.MatchesConic(unchanged.Curve, carried.Frame, carried.Radius, carried.Radius)).IsFalse();

        await Assert.That(BrepOperations.TryRoundSelectedEdges(edited, Picks(floor, 5), out var output, out var made)).IsFalse();
        await Assert.That(output).IsNull();
        await Assert.That(made.IsEmpty).IsTrue();
    }

    /// <summary>Admits an elevated straight chart and refuses a folded cylinder whose four held trims still lift.</summary>
    [Test]
    public async Task Should_refuse_a_folded_rear_chart_with_the_same_boundary_and_cylinder_locus()
    {
        var (record, source, floor) = CreatePocket();
        var faceId = new BrepFaceId(Enumerable.Range(0, record.Faces.Length)
            .First(i => record.Faces[i].SurfaceLabel is CylinderSurfaceRecord));
        var oldFace = record.Faces[faceId.Index];
        var oldChart = source.GetFace(faceId).NurbsForm;
        await Assert.That((oldChart.DegreeU, oldChart.DegreeV, oldChart.DomainU.Start, oldChart.DomainU.End))
            .IsEqualTo((1, 2, 0d, 12d));

        var elevated = oldChart.ElevateDegreeU(3);
        var controls = elevated.ControlPoints.ToArray();
        var exact = WithControls(controls);
        var picks = Picks(floor, 5);
        await Assert.That(BrepOperations.TryRoundSelectedEdges(exact, picks, out _, out _)).IsTrue();

        // With t = U/12 this change is 432(t-1/6)^2(1-t) along the middle angular control.
        // It vanishes at the two axial trims and preserves the transverse derivative at the top. Both angular trims are unchanged.
        controls[1] = controls[1] with { Z = controls[1].Z + 12 };
        controls[4] = controls[4] with { Z = controls[4].Z - 40 };
        controls[7] = controls[7] with { Z = controls[7].Z + 100 };
        var folded = WithControls(controls);
        folded.ValidateTopology(requireMatchingTrimParameters: true);
        var malformed = BrepConverter.ToKernel(folded, validateTopology: true);
        var rear = malformed.GetFace(faceId);
        if (rear.SurfaceLabel is not CylinderFaceLabel label)
            throw new InvalidOperationException("The folded test must retain its cylinder label.");
        await Assert.That(rear.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(label.Frame, label.Radius))).IsTrue();
        await Assert.That(rear.Surface.Evaluate(6, .5).Z).IsGreaterThan(25);
        var full = malformed.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));

        var origin = source.Vertices[0].Point;
        var extent = source.Vertices.ToArray().Max(vertex =>
            Math.Max(vertex.Point.MaximumMagnitude, vertex.Point.OffsetFrom(origin).MaximumMagnitude));
        var liftAllowance = 8 * CertifiedGeometry.Gamma(512) * extent;
        foreach (var edge in source.GetFaceEdgeIds(faceId))
            await Assert.That(malformed.TryBoundEdgeTrimGap(edge, liftAllowance, out _)).IsTrue().Because($"held edge {edge.Index}");
        await Assert.That(BrepOperations.TryRoundSelectedEdges(folded, picks, out var output, out var made)).IsFalse();
        await Assert.That(output).IsNull();
        await Assert.That(made.IsEmpty).IsTrue();

        BrepRecord WithControls(Point3d[] points)
        {
            var form = new SplineSurfaceRecord(elevated.DegreeU, elevated.DegreeV, [.. points.Select(p => new Coordinate3(p.X, p.Y, p.Z))],
                [.. elevated.KnotsU], [.. elevated.KnotsV], [.. elevated.Weights]);
            return record with { Faces = record.Faces.SetItem(faceId.Index, oldFace with { Surface = form }) };
        }
    }

    private static (BrepRecord Record, Brep Body, BrepEdgeId[] Floor) CreatePocket()
    {
        var outer = BrepPrimitives.CreateBox(Frame3d.Identity, 40, 20, 20);
        var cutter = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(10, -2, 10)), 20, 12, 12);
        var back = EdgeIds(cutter).Where(id =>
        {
            var edge = cutter.GetEdge(id);
            var start = At(edge, 0);
            var end = At(edge, 1);
            return Math.Abs(start.Y - 10) < 1e-8 && Math.Abs(end.Y - 10) < 1e-8 && Math.Abs(start.Z - end.Z) > 11;
        }).ToArray();
        if (back.Length != 2 || !BrepOperations.TryRoundSelectedBoxEdges(BrepConverter.ToRecordWithRadialUses(cutter),
                Picks(back, 2), out var tool, out _))
            throw new InvalidOperationException("The R2 pocket cutter could not be rounded.");

        var record = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(outer), tool,
            BrepBooleanOperation.Difference, Brep.DefaultTolerance);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var floor = EdgeIds(body).Where(id =>
        {
            var edge = body.GetEdge(id);
            return Math.Abs(At(edge, 0).Z - 10) < 1e-8 && Math.Abs(At(edge, 1).Z - 10) < 1e-8 &&
                Math.Abs(At(edge, .5).Z - 10) < 1e-8 && At(edge, .5).Y > 1e-8;
        }).ToArray();
        if (floor.Length != 5)
            throw new InvalidOperationException("The open U-shaped floor requires five selected edges.");
        return (record, body, floor);
    }

    private static async Task CheckRetainedEdgeProperties(BrepRecord old, Brep source, BrepRecord rounded, Brep body, double radius)
    {
        (Point3d A, Point3d B)[] crown = [(new(10, 8, 20), new(12, 10, 20)), (new(30, 8, 20), new(28, 10, 20))];
        foreach (var (a, b) in crown)
        {
            var oldTop = FindEdge(source, a, b);
            var newTop = FindEdge(body, a, b);
            var original = source.GetEdge(oldTop);
            var retained = body.GetEdge(newTop);
            await Assert.That(old.Edges[oldTop.Index].CurveLabel is CircleRecord).IsTrue();
            await Assert.That(rounded.Edges[newTop.Index].CurveLabel).IsEqualTo(old.Edges[oldTop.Index].CurveLabel);
            await Assert.That(retained.Interval).IsEqualTo(original.Interval);
            await Assert.That(At(retained, 0).OffsetFrom(At(original, 0)).Length).IsLessThan(1e-9);
            await Assert.That(At(retained, 1).OffsetFrom(At(original, 1)).Length).IsLessThan(1e-9);
            await Assert.That(retained.Tolerance).IsEqualTo(original.Tolerance);
            await Assert.That(rounded.Edges[newTop.Index].IsRayTraversalReversed).IsEqualTo(old.Edges[oldTop.Index].IsRayTraversalReversed);
            await Assert.That(body.TryBoundEdgeTrimGap(newTop, 1e-8, out _)).IsTrue();
        }

        var oldRail = FindEdge(source, new(30, 0, 10), new(30, 0, 20));
        var newRail = FindEdge(body, new(30, 0, 10 + radius), new(30, 0, 20));
        var oldOpening = FindEdge(source, new(10, 0, 10), new(30, 0, 10));
        var newOpening = FindEdge(body, new(10 + radius, 0, 10), new(30 - radius, 0, 10));
        foreach (var (before, after) in new[] { (oldRail, newRail), (oldOpening, newOpening) })
        {
            var prior = source.GetEdge(before);
            var next = body.GetEdge(after);
            var reversed = At(prior, 1).OffsetFrom(At(prior, 0)).Dot(At(next, 1).OffsetFrom(At(next, 0))) < 0;
            await Assert.That(prior.Tolerance).IsGreaterThan(0);
            await Assert.That(next.Tolerance).IsEqualTo(prior.Tolerance);
            await Assert.That(rounded.Edges[after.Index].IsRayTraversalReversed)
                .IsEqualTo(old.Edges[before.Index].IsRayTraversalReversed ^ reversed);
        }
    }

    private static async Task VerifySixCornerSeams(Brep body, HashSet<BrepFaceId> patches, double radius)
    {
        var material = body.Regions.ToArray().Single(region => !region.IsExterior && !region.IsVoid);
        var sides = body.GetShell(material.Shells[0]).Faces.ToArray().ToDictionary(side => side.Face);
        var z = 10 + radius;
        (Point3d A, Point3d B, Point3d Pole)[] corners =
        [(new(10, 8, z), new(12, 10, z), new(10 + radius, 10 - radius, 10)),
         (new(30, 8, z), new(28, 10, z), new(30 - radius, 10 - radius, 10))];
        foreach (var (a, b, pole) in corners)
            foreach (var (start, end) in new[] { (a, b), (a, pole), (b, pole) })
            {
                var id = FindEdge(body, start, end);
                var edge = body.GetEdge(id);
                var uses = body.GetRadialEdgeUses(id).ToArray();
                await Assert.That(uses.Length).IsEqualTo(2);
                await Assert.That(uses.Count(use => patches.Contains(use.Face))).IsEqualTo(1);
                await Assert.That(edge.Tolerance <= 8e-5).IsTrue();
                foreach (var station in new[] { .25, .5, .75 })
                {
                    var parameter = edge.Interval.Evaluate(station);
                    if (!body.TryGetEdgeUseFaceFrame(uses[0], parameter, sides[uses[0].Face], out var first) ||
                        !body.TryGetEdgeUseFaceFrame(uses[1], parameter, sides[uses[1].Face], out var second))
                        throw new InvalidOperationException("A tight pocket seam has no regular interior face frame.");
                    await Assert.That(first.Normal.Direction.Dot(second.Normal.Direction)).IsEqualTo(1).Within(1e-9);
                    foreach (var use in uses)
                    {
                        var face = body.GetFace(use.Face);
                        var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                        var uv = trim.ParameterCurve.Evaluate(parameter);
                        await Assert.That(face.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(edge.Curve.Evaluate(parameter)).Length).IsLessThan(1e-6);
                    }
                }
            }
    }

    private static BrepEdgeId FindEdge(Brep body, Point3d a, Point3d b) => EdgeIds(body).Single(id =>
    {
        var edge = body.GetEdge(id);
        var start = At(edge, 0);
        var end = At(edge, 1);
        return start.OffsetFrom(a).Length < 1e-9 && end.OffsetFrom(b).Length < 1e-9 ||
            start.OffsetFrom(b).Length < 1e-9 && end.OffsetFrom(a).Length < 1e-9;
    });

    private static IEnumerable<BrepEdgeId> EdgeIds(Brep body) => Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i));

    private static BrepEdgeRound[] Picks(IEnumerable<BrepEdgeId> edges, double radius) => edges.Select(id => new BrepEdgeRound(id, radius)).ToArray();

    private static Point3d At(BrepEdge edge, double fraction) => edge.Curve.Evaluate(edge.Interval.Evaluate(fraction));
}
