// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeWindowMitreRoundTests
{
    private const double TrimTolerance = 4e-5;

    /// <summary>Rounds the two selected front edges of the native #23151 window and proves both mitres on the retained solid.</summary>
    [Test]
    [Arguments(0d, 248357.25d, 92.5171990352486d)]
    [Arguments(.002d, 248357.28420833332d, 92.51720275042476d)]
    [Arguments(.02d, 248357.59208333332d, 92.51723820407676d)]
    [Arguments(.05d, 248358.10520833335d, 92.51730536166868d)]
    [Arguments(.1d, 248358.96041666664d, 92.517439702032d)]
    [Arguments(.2d, 248360.67083333334d, 92.51779241986699d)]
    public async Task Should_round_both_sides_of_the_near_tangent_window_rim(double step, double expectedStockVolume,
        double expectedRemovedVolume)
    {
        var plate = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-120, 0, -70)), 240, 10, 160);
        var cutter = BrepPrimitives.CreateLinearSweep(WindowProfile(step), new(0, 1, 0), 40);
        var input = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(plate), BrepConverter.ToRecordWithRadialUses(cutter),
            BrepBooleanOperation.Difference);
        input.ValidateTopology(requireMatchingTrimParameters: true);
        var stock = BrepConverter.ToKernel(input, validateTopology: true);
        var before = stock.GetVolume(1e-9);
        await Assert.That(before).IsEqualTo(expectedStockVolume).Within(1e-5);
        var snapshot = JsonSerializer.Serialize(input);
        var selected = Enumerable.Range(0, stock.Edges.Length).Select(i => new BrepEdgeId(i))
            .Where(id => IsFrontRim(stock.GetEdge(id)))
            .OrderByDescending(id => stock.GetEdge(id).Curve.Evaluate(stock.GetEdge(id).Interval.Midpoint).X).ToArray();
        await Assert.That(selected.Length).IsEqualTo(2);
        var requested = selected.Select(id => new BrepEdgeRound(id, 1)).ToArray();
        var accepted = BrepOperations.TryRoundSelectedEdges(input, requested, out var rounded, out var made);
        await Assert.That(accepted).IsTrue();

        var output = rounded!;
        output.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(output, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((10, 22, 14));
        await Assert.That(before - body.GetVolume(1e-9)).IsEqualTo(expectedRemovedVolume).Within(expectedRemovedVolume * 1e-6);

        await Assert.That(made.Distinct().Count()).IsEqualTo(2);
        var mitres = body.GetFaceEdgeIds(made[0]).Intersect(body.GetFaceEdgeIds(made[1])).ToArray();
        await Assert.That(mitres.Length).IsEqualTo(2);
        foreach (var id in mitres)
        {
            var uses = body.GetRadialEdgeUses(id).ToArray();
            await Assert.That(uses.Select(use => use.Face).ToArray()).IsEquivalentTo(made.ToArray());
            await Assert.That(uses[0].IsUpper ^ uses[1].IsUpper).IsTrue();
        }
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var acceptedGap = body.TryBoundEdgeTrimGap(new(i), TrimTolerance, out var upper);
            await Assert.That(acceptedGap && upper <= TrimTolerance).IsTrue().Because($"every trim of E{i} must lift onto its edge");
        }

        // The new topology may renumber the old entities. Match the source charts and held
        // carriers by their actual stored geometry, then verify their radial face ancestry.
        var oldFaces = Enumerable.Range(0, stock.Faces.Length).Select(i => new BrepFaceId(i)).ToArray();
        var retainedFaces = oldFaces.Select(id => Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))
            .Where(candidate => !made.Contains(candidate))
            .Single(candidate => HaveSameForm(stock.GetFace(id).NurbsForm, body.GetFace(candidate).NurbsForm))).ToArray();
        var firstOwners = Owners(stock, selected[0]);
        var secondOwners = Owners(stock, selected[1]);
        var originalWalls = firstOwners.Except(secondOwners).Concat(secondOwners.Except(firstOwners)).ToArray();
        var held = Enumerable.Range(0, stock.Edges.Length).Select(i => new BrepEdgeId(i)).Where(id =>
            !selected.Contains(id) && !Owners(stock, id).All(owner => originalWalls.Contains(owner))).ToArray();
        await Assert.That(held.Length).IsEqualTo(14);
        var newEdges = output.Edges.Select(EdgeSignature).ToArray();
        foreach (var original in held)
        {
            var signature = EdgeSignature(input.Edges[original.Index]);
            var preserved = new BrepEdgeId(Enumerable.Range(0, newEdges.Length).Single(i => newEdges[i] == signature));
            var owners = Owners(stock, original).Select(id => retainedFaces[id.Index]).ToArray();
            await Assert.That(Owners(body, preserved)).IsEquivalentTo(owners);
        }
    }

    private static BSplineCurve[] WindowProfile(double step)
    {
        const double y = -10;
        double[] knots = [0, 0, 0, 0, 1d / 6, 2d / 6, 3d / 6, 4d / 6, 5d / 6, 1, 1, 1, 1];
        Point3d[] right = [new(0, y, -40), new(25, y, -40), new(55, y, -38), new(75, y, -20), new(80, y, 10),
            new(72, y, 40), new(50, y, 58), new(25, y, 60), new(0, y, 60)];
        Point3d[] left = [new(0, y, 60), new(-25, y, 60 + step), new(-50, y, 58), new(-72, y, 40), new(-80, y, 10),
            new(-75, y, -20), new(-55, y, -38), new(-25, y, -40 + step), new(0, y, -40)];
        return [new(3, right, knots), new(3, left, knots)];
    }

    private static bool IsFrontRim(BrepEdge edge)
    {
        const double reach = 1e-7;
        var low = new Point3d(0, 0, -40);
        var high = new Point3d(0, 0, 60);
        var a = edge.Curve.Evaluate(edge.Interval.Min, SplineKnotSide.Right);
        var b = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
        return a.OffsetFrom(low).Length <= reach && b.OffsetFrom(high).Length <= reach ||
            b.OffsetFrom(low).Length <= reach && a.OffsetFrom(high).Length <= reach;
    }

    private static bool HaveSameForm(BSplineSurface old, BSplineSurface current) =>
        old.ControlPoints.SequenceEqual(current.ControlPoints) && old.Weights.SequenceEqual(current.Weights) &&
        old.KnotsU.SequenceEqual(current.KnotsU) && old.KnotsV.SequenceEqual(current.KnotsV);

    private static BrepFaceId[] Owners(Brep body, BrepEdgeId id) =>
        body.GetRadialEdgeUses(id).ToArray().Select(use => use.Face).ToArray();

    private static (string Curve, string Label, double Start, double End) EdgeSignature(EdgeRecord edge) =>
        (JsonSerializer.Serialize(edge.Curve), JsonSerializer.Serialize(edge.CurveLabel), edge.Start, edge.End);
}
