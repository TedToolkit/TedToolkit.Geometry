// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Applies the owned offset-edge slots in solidcore/src/offset/offset_executive/crossing_loops.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class NativeDrilledHalfTorusEdgeHistoryTests
{
    /// <summary>Reports the offset seam and opening segments on the same source rail across the two drilled half-torus outcomes.</summary>
    [Test]
    [Arguments(37.04998, .8, false)]
    [Arguments(37, .01, true)]
    public async Task Should_trace_divided_inset_edges_to_the_corresponding_stock_slots(double center, double wall, bool retainShortSeams)
    {
        var torus = BrepPrimitives.CreateTorus(Frame3d.Identity, 30, 8);
        var upper = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-40, -40, 0)), 80, 80, 16);
        var half = Brep.Boolean(torus, upper, BrepBooleanOperation.Intersection);
        var tool = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(center, 0, 0)), .95, 4);
        var canonical = BrepConverter.ToRecordWithRadialUses(Brep.Boolean(half, tool, BrepBooleanOperation.Difference));
        var input = retainShortSeams ? ReverseEdgeStorage(canonical) : canonical;
        input.ValidateTopology(requireMatchingTrimParameters: true);
        var stock = BrepConverter.ToKernel(input, validateTopology: true);
        var floor = FaceWith(face => face.Loops.Length == 3);
        var stockTorus = FaceWith(face => face.SurfaceLabel is TorusFaceLabel);
        var stockDrill = FaceWith(face => face.SurfaceLabel is CylinderFaceLabel);
        var stockCeiling = new BrepFaceId(Enumerable.Range(0, stock.Faces.Length).Single(i =>
            i != floor.Index && i != stockTorus.Index && i != stockDrill.Index));

        var result = BrepOperations.ShellWithHistory(input, -wall, [floor]);

        result.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var shell = BrepConverter.ToKernel(result.Body, validateTopology: true);
        var history = result.History;
        history.ValidateCounts(new(shell.Faces.Length, shell.Edges.Length), [new(stock.Faces.Length, stock.Edges.Length)]);
        await Assert.That(shell.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();

        var insetTorus = InsetFace(stockTorus);
        var insetDrill = InsetFace(stockDrill);
        var insetCeiling = InsetFace(stockCeiling);
        var collars = Enumerable.Range(0, shell.Faces.Length).Where(i => history.Faces[i].Origins
            .SequenceEqual([BrepHistoryFaceOrigin.Face(0, floor.Index)])).Select(i => new BrepFaceId(i)).ToArray();

        var newMeridians = EdgesBetween(shell, insetTorus, insetTorus).OrderBy(edge => Midpoint(shell, edge).Z).ToArray();
        var oldMeridians = EdgesBetween(stock, stockTorus, stockTorus).OrderBy(edge => Midpoint(stock, edge).Z).ToArray();
        await Assert.That(oldMeridians.Length).IsEqualTo(2);
        await Assert.That(newMeridians.Length).IsEqualTo(retainShortSeams ? 2 : 1);
        await AssertOrigin(newMeridians[^1], oldMeridians[^1]);
        var newDrillSeams = EdgesBetween(shell, insetDrill, insetDrill).ToArray();
        await Assert.That(newDrillSeams.Length).IsEqualTo(retainShortSeams ? 1 : 0);
        if (retainShortSeams)
        {
            await AssertOrigin(newMeridians[0], oldMeridians[0]);
            await AssertOrigin(newDrillSeams.Single(), EdgesBetween(stock, stockDrill, stockDrill).Single());
        }

        var oldEquator = EdgesBetween(stock, floor, stockTorus).Single(edge => AtOuterEquator(stock, edge, 38));
        var newEquator = collars.SelectMany(collar => EdgesBetween(shell, collar, insetTorus))
            .Single(edge => AtOuterEquator(shell, edge, 38 - wall));
        await AssertOrigin(newEquator, oldEquator);
        var oldMouth = EdgesBetween(stock, floor, stockDrill).ToDictionary(edge => Quadrant(stock, edge));
        var newMouth = collars.SelectMany(collar => EdgesBetween(shell, collar, insetDrill)).ToArray();
        await Assert.That(oldMouth.Count).IsEqualTo(4);
        await Assert.That(newMouth.Length).IsEqualTo(4);
        foreach (var edge in newMouth)
            await AssertOrigin(edge, oldMouth[Quadrant(shell, edge)]);

        var intersections = EdgesBetween(shell, insetTorus, insetDrill).Concat(EdgesBetween(shell, insetTorus, insetCeiling))
            .Concat(EdgesBetween(shell, insetDrill, insetCeiling)).ToArray();
        await Assert.That(intersections.Length).IsEqualTo(5);
        await Assert.That(intersections.All(edge => history.Edges[edge.Index].Origins.IsEmpty)).IsTrue();

        BrepFaceId FaceWith(Func<BrepFace, bool> match) => new(Enumerable.Range(0, stock.Faces.Length)
            .Single(i => match(stock.GetFace(new(i)))));

        BrepFaceId InsetFace(BrepFaceId old) => new(Enumerable.Range(0, shell.Faces.Length).Single(i =>
            history.Faces[i].Origins.SequenceEqual([BrepHistoryFaceOrigin.Offset(0, old.Index)])));

        async Task AssertOrigin(BrepEdgeId current, BrepEdgeId original) => await Assert.That(history.Edges[current.Index].Origins.Single())
            .IsEqualTo(new BrepHistoryEdgeOrigin.Edge(0, original.Index));

        int Quadrant(Brep body, BrepEdgeId edge)
        {
            var point = Midpoint(body, edge);
            var angle = Math.Atan2(point.Y, point.X - center);
            return (int)((angle < 0 ? angle + Math.Tau : angle) / (Math.PI / 2));
        }
    }

    private static bool AtOuterEquator(Brep body, BrepEdgeId edge, double radius)
    {
        var point = Midpoint(body, edge);
        return Math.Abs(point.Z) < 1e-8 && Math.Abs(double.Hypot(point.X, point.Y) - radius) < 1e-8;
    }

    private static Point3d Midpoint(Brep body, BrepEdgeId edge)
    {
        var curve = body.GetEdge(edge);
        return curve.Curve.Evaluate(curve.Interval.Midpoint);
    }

    private static IEnumerable<BrepEdgeId> EdgesBetween(Brep body, BrepFaceId first, BrepFaceId last) =>
        Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).Where(edge =>
            body.GetRadialEdgeUses(edge) is [var a, var b] &&
            (a.Face == first && b.Face == last || a.Face == last && b.Face == first));

    private static BrepRecord ReverseEdgeStorage(BrepRecord record) => record with
    {
        Edges = [.. record.Edges.Reverse()],
        Loops = [.. record.Loops.Select(loop => loop with
        {
            Trims = [.. loop.Trims.Select(trim => trim with
            {
                Edge = trim.Edge is int index ? record.Edges.Length - 1 - index : null,
            })],
        })],
    };
}
