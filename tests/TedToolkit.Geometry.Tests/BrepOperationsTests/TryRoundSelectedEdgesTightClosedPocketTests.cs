// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays #15487 in SolidCore issue_2403_chain_over_end_curve.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TryRoundSelectedEdgesTightClosedPocketTests
{
    /// <summary>Rounds the eight floor edges while retaining the roof hole and closing all four tight bridges.</summary>
    [Test]
    [Arguments(5.5)]
    [Arguments(8d)]
    [Arguments(9.5)]
    public async Task Should_round_the_complete_closed_floor_with_an_annular_roof(double radius)
    {
        var (stock, before, floor) = CreateClosedPocket();
        var sourceCheck = before.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(sourceCheck.IsValid).IsTrue().Because(string.Join(" | ", sourceCheck.Findings));
        await Assert.That((before.Faces.Length, before.Edges.Length, before.Vertices.Length)).IsEqualTo((15, 36, 24));
        if (!BrepOperations.TryRoundSelectedEdges(stock, Picks(floor, radius), out var rounded, out var made))
            throw new InvalidOperationException("The complete closed pocket floor was refused.");
        rounded.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(rounded, validateTopology: true);
        var full = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((23, 48, 28));
        await Assert.That(made.Length).IsEqualTo(8);
        await Assert.That(made.Count(id => rounded.Faces[id.Index].SurfaceLabel is CylinderSurfaceRecord label && label.Radius == radius))
            .IsEqualTo(4);
        var patches = made.Where(id => rounded.Faces[id.Index].Surface is { DegreeU: 2, DegreeV: 2, Weights.Length: 9 }).ToHashSet();
        await Assert.That(patches.Count).IsEqualTo(4);

        var oldCylinders = stock.Faces.Select(face => face.SurfaceLabel).OfType<CylinderSurfaceRecord>().ToHashSet();
        var retained = rounded.Faces.Select(face => face.SurfaceLabel).OfType<CylinderSurfaceRecord>().Where(label => label.Radius == 5);
        await Assert.That(oldCylinders.Count).IsEqualTo(4);
        await Assert.That(oldCylinders.SetEquals(retained)).IsTrue();
        await VerifyRoof(stock, before, rounded, body);

        var added = body.GetVolume(1e-10) - before.GetVolume(1e-10);
        var expected = (200 - 8 * radius) * (1 - Math.PI / 4) * radius * radius +
            4 * (radius / 3) * (radius * radius - 25 * (1 - Math.PI / 4));
        await Assert.That(added).IsEqualTo(expected).Within(1e-9 * expected);
        await VerifyTwelveSeams(body, patches, radius);
    }

    /// <summary>Refuses a radius that reaches the roof and a floor chain missing one corner edge.</summary>
    [Test]
    public async Task Should_refuse_a_closed_floor_that_has_no_wall_span_or_an_incomplete_chain()
    {
        var (stock, _, floor) = CreateClosedPocket();
        foreach (var selection in new[] { Picks(floor, 10), Picks(floor[..^1], 8) })
        {
            await Assert.That(BrepOperations.TryRoundSelectedEdges(stock, selection, out var result, out var made)).IsFalse();
            await Assert.That(result).IsNull();
            await Assert.That(made.IsEmpty).IsTrue();
        }
    }

    private static (BrepRecord Record, Brep Body, BrepEdgeId[] Floor) CreateClosedPocket()
    {
        var plate = BrepPrimitives.CreateBox(Frame3d.Identity, 100, 60, 20);
        var cutter = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(20, 10, 10)), 60, 40, 12);
        var verticals = Edges(cutter).Where(id =>
        {
            var edge = cutter.GetEdge(id);
            return Math.Abs(At(edge, 0).Z - At(edge, 1).Z) > 11;
        }).ToArray();
        if (verticals.Length != 4 || !BrepOperations.TryRoundSelectedBoxEdges(BrepConverter.ToRecordWithRadialUses(cutter),
                Picks(verticals, 5), out var tool, out _))
            throw new InvalidOperationException("The R5 closed pocket cutter could not be rounded.");

        var stock = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(plate), tool,
            BrepBooleanOperation.Difference, Brep.DefaultTolerance);
        var body = BrepConverter.ToKernel(stock, validateTopology: true);
        var floor = Edges(body).Where(id => new[] { 0d, .5, 1d }.All(t => Math.Abs(At(body.GetEdge(id), t).Z - 10) < 1e-8)).ToArray();
        if (floor.Length != 8)
            throw new InvalidOperationException("The closed floor requires eight edge picks.");
        return (stock, body, floor);
    }

    private static async Task VerifyRoof(BrepRecord stock, Brep before, BrepRecord rounded, Brep body)
    {
        var old = stock.Faces.Single(face => face.Loops.Length == 2);
        var roof = rounded.Faces.Single(face => face.Loops.Length == 2);
        await Assert.That((rounded.Loops[roof.Loops[0]].Trims.Length, rounded.Loops[roof.Loops[1]].Trims.Length)).IsEqualTo((4, 8));
        var oldHole = stock.Loops[old.Loops[1]].Trims.Select(trim => new BrepEdgeId(trim.Edge!.Value)).ToArray();
        await Assert.That(oldHole.Count(id => stock.Edges[id.Index].CurveLabel is CircleRecord)).IsEqualTo(4);
        foreach (var previousId in oldHole)
        {
            var previous = before.GetEdge(previousId);
            var a = At(previous, 0);
            var b = At(previous, 1);
            var id = FindEdge(body, a, b);
            var edge = body.GetEdge(id);
            var reverse = At(edge, 0).OffsetFrom(b).Length < 1e-9;
            await Assert.That(previous.Tolerance).IsGreaterThan(0);
            await Assert.That(edge.Tolerance).IsEqualTo(previous.Tolerance);
            await Assert.That(rounded.Edges[id.Index].CurveLabel).IsEqualTo(stock.Edges[previousId.Index].CurveLabel);
            await Assert.That(rounded.Edges[id.Index].IsRayTraversalReversed)
                .IsEqualTo(stock.Edges[previousId.Index].IsRayTraversalReversed ^ reverse);
            if (stock.Edges[previousId.Index].CurveLabel is CircleRecord)
            {
                await Assert.That(reverse).IsFalse();
                await Assert.That(edge.Interval).IsEqualTo(previous.Interval);
                await Assert.That(body.TryBoundEdgeTrimGap(id, 1e-8, out _)).IsTrue();
            }
        }
    }

    private static async Task VerifyTwelveSeams(Brep body, HashSet<BrepFaceId> patches, double radius)
    {
        var material = body.Regions.ToArray().Single(region => !region.IsExterior && !region.IsVoid);
        var sides = body.GetShell(material.Shells[0]).Faces.ToArray().ToDictionary(side => side.Face);
        var z = 10 + radius;
        (Point3d A, Point3d B, Point3d Pole)[] corners =
        [(new(20, 45, z), new(25, 50, z), new(20 + radius, 50 - radius, 10)),
         (new(75, 50, z), new(80, 45, z), new(80 - radius, 50 - radius, 10)),
         (new(80, 15, z), new(75, 10, z), new(80 - radius, 10 + radius, 10)),
         (new(25, 10, z), new(20, 15, z), new(20 + radius, 10 + radius, 10))];
        foreach (var (a, b, pole) in corners)
            foreach (var (start, end) in new[] { (a, b), (a, pole), (b, pole) })
            {
                var id = FindEdge(body, start, end);
                var edge = body.GetEdge(id);
                var uses = body.GetRadialEdgeUses(id).ToArray();
                await Assert.That(uses.Length).IsEqualTo(2);
                await Assert.That(uses.Count(use => patches.Contains(use.Face))).IsEqualTo(1);
                foreach (var t in new[] { .25, .5, .75 })
                {
                    var parameter = edge.Interval.Evaluate(t);
                    if (!body.TryGetEdgeUseFaceFrame(uses[0], parameter, sides[uses[0].Face], out var first) ||
                        !body.TryGetEdgeUseFaceFrame(uses[1], parameter, sides[uses[1].Face], out var second))
                        throw new InvalidOperationException("A tight closed-pocket seam has no regular interior frame.");
                    await Assert.That(first.Normal.Direction.Dot(second.Normal.Direction)).IsEqualTo(1).Within(1e-9);
                    foreach (var use in uses)
                    {
                        var face = body.GetFace(use.Face);
                        var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                        var uv = trim.ParameterCurve.Evaluate(parameter);
                        var point = face.Surface.Evaluate(uv.X, uv.Y);
                        await Assert.That(point.OffsetFrom(edge.Curve.Evaluate(parameter)).Length).IsLessThan(1e-6);
                    }
                }
            }
    }

    private static BrepEdgeId FindEdge(Brep body, Point3d a, Point3d b) => Edges(body).Single(id =>
    {
        var edge = body.GetEdge(id);
        var p = At(edge, 0);
        var q = At(edge, 1);
        return p.OffsetFrom(a).Length < 1e-9 && q.OffsetFrom(b).Length < 1e-9 ||
            p.OffsetFrom(b).Length < 1e-9 && q.OffsetFrom(a).Length < 1e-9;
    });

    private static IEnumerable<BrepEdgeId> Edges(Brep body) => Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i));

    private static BrepEdgeRound[] Picks(IEnumerable<BrepEdgeId> ids, double radius) => ids.Select(id => new BrepEdgeRound(id, radius)).ToArray();

    private static Point3d At(BrepEdge edge, double fraction) => edge.Curve.Evaluate(edge.Interval.Evaluate(fraction));
}
