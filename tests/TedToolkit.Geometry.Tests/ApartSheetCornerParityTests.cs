// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts kernel-solidcore/src/surface_extend.rs::a_part_apart_stays_apart_when_two_strips_meet
// and a_far_part_apart_does_not_stop_two_strips_meeting (#31352).

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class ApartSheetCornerParityTests
{
    private static readonly Point3d Corner = new(20, 20, 0);

    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_size_the_run_from_the_picked_component_and_keep_the_other_chart_apart(bool remote, bool spareFirst)
    {
        var alpha = Math.PI / 6;
        var beta = Math.PI / 12;
        var x = 20 + 5 * Math.Cos(alpha);
        var spareArea = remote ? 100d : 30d;
        var rectangle = remote
            ? BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)),
                new(2e7, 0, 2e7 + 10, 10))
            : BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(new(0, 0, 2.5), new(1, 0, 0), new(0, 1, 0)),
                new(x, 22, x + 5, 28));
        var plate = FoldedPlate(30, 5, 15, 8);
        var source = BrepStitcher.Compose(spareFirst ? [rectangle, plate] : [plate, rectangle], preserveRadialOrder: true);
        var spare = new BrepFaceId(spareFirst ? 0 : 3);
        var floor = new BrepFaceId(spareFirst ? 1 : 0);
        var first = new BrepFaceId(floor.Index + 1);
        var second = new BrepFaceId(floor.Index + 2);
        foreach (var i in Enumerable.Range(0, 4))
            source = source.WithFaceMassAttribute(new(i), new(i + 2, .5));
        var boundary = source.GetFaceEdgeIds(spare);
        source = source.WithEdgeMassAttribute(boundary[0], new(7, .25));
        var a = Pick(source, first);
        var b = Pick(source, second);
        await Assert.That(source.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(source.Shells.Length).IsEqualTo(2);
        await Assert.That(Area(source)).IsEqualTo(660 + spareArea).Within(1e-6);

        var direct = source.ExtendSheetCorner([a, b]);
        var record = BrepConverter.ToRecordWithRadialUses(source);
        var portable = BrepOperations.ExtendSheetCorner(record, [b, a]);
        var replay = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(portable.Edges.All(e => e.Uses.HasValue)).IsTrue();
        var rise = 8 * Math.Sin(beta);
        var p = new Point3d(20 + rise / Math.Tan(alpha), 20 + 8 * Math.Cos(beta), rise);
        var q = new Point3d(x, 20 + 2.5 / Math.Tan(beta), 2.5);
        var growX = 25 * Math.Sin(alpha) / (2 * Math.Tan(beta));
        var growY = 64 * Math.Sin(beta) / (2 * Math.Tan(alpha));
        foreach (var body in new[] { direct, replay })
        {
            await Assert.That(body.CheckTopology().Length).IsEqualTo(0);
            await Assert.That(body.Shells.Length).IsEqualTo(source.Shells.Length);
            await Assert.That(body.Faces.Length).IsEqualTo(4);
            await Assert.That(body.Edges.Length).IsEqualTo(14);
            await Assert.That(body.Vertices.Length).IsEqualTo(12);
            await Assert.That(body.GetFaceArea(floor)).IsEqualTo(400d).Within(1e-6);
            await Assert.That(body.GetFaceArea(first)).IsEqualTo(100 + growX).Within(1e-6);
            await Assert.That(body.GetFaceArea(second)).IsEqualTo(160 + growY).Within(1e-6);
            await Assert.That(body.GetFaceArea(spare)).IsEqualTo(spareArea).Within(1e-7);
            await Assert.That(Area(body)).IsEqualTo(660 + spareArea + growX + growY).Within(1e-6);
            for (var i = 0; i < 4; i++)
            {
                var before = source.GetFace(new(i));
                var kept = body.GetFace(new(i));
                await Assert.That(kept.MassAttribute).IsEqualTo(before.MassAttribute);
                var oldPlane = before.Plane ?? throw new InvalidOperationException("Expected an original plane.");
                var newPlane = kept.Plane ?? throw new InvalidOperationException("Expected a preserved chart.");
                await Assert.That(newPlane.Origin).IsEqualTo(oldPlane.Origin);
                await Assert.That(newPlane.AxisU).IsEqualTo(oldPlane.AxisU);
                await Assert.That(newPlane.AxisV).IsEqualTo(oldPlane.AxisV);
                if (i == spare.Index || i == floor.Index)
                    await Assert.That(kept.Surface.ActiveSurfaceBounds).IsEqualTo(before.Surface.ActiveSurfaceBounds);
            }

            var seam = body.GetFaceEdgeIds(first).Intersect(body.GetFaceEdgeIds(second)).Single();
            await CheckRoute(body, seam, Corner, p, 2);
            var free = body.GetFaceEdgeIds(first).Single(id => Joins(body, id, p, q));
            await CheckRoute(body, free, p, q, 1);
            await Assert.That(body.GetFaceEdgeIds(first).Length).IsEqualTo(5);
            await Assert.That(body.GetFaceEdgeIds(second).Length).IsEqualTo(4);
            await Assert.That(body.Vertices.ToArray().Any(v => Near(v.Point, q))).IsTrue();

            var retained = body.GetFaceEdgeIds(spare);
            await Assert.That(retained.Length).IsEqualTo(4);
            var savedUses = DetachedSides(source, spare);
            await Assert.That(DetachedSides(body, spare).SequenceEqual(savedUses)).IsTrue();
            for (var i = 0; i < retained.Length; i++)
            {
                var was = source.GetEdge(boundary[i]);
                var now = body.GetEdge(retained[i]);
                await Assert.That(now.MassAttribute).IsEqualTo(was.MassAttribute);
                await Assert.That(now.Interval).IsEqualTo(was.Interval);
                await Assert.That(body.GetRadialEdgeUses(retained[i]).SequenceEqual(source.GetRadialEdgeUses(boundary[i]))).IsTrue();
                await CheckRoute(body, retained[i], was.Curve.Evaluate(was.Interval.Min), was.Curve.Evaluate(was.Interval.Max), 1);
            }

            if (!remote)
            {
                // These points are on the newly extended top rail. The nearby
                // shelf must retain its own unsplit edge over the common run.
                Point3d low = new(x, 22, 2.5), high = new(x, 28, 2.5);
                var ledge = retained.Single(id => Joins(body, id, low, high));
                var rail = body.GetFaceEdgeIds(first).Single(id => Joins(body, id, new(x, 0, 2.5), q));
                await Assert.That(ledge).IsNotEqualTo(rail);
                foreach (var station in new[] { low, new(x, 25, 2.5), high })
                    await Assert.That(body.ClosestPointOnEdge(rail, station) is { Distance: < 1e-8 }).IsTrue();
            }
        }
        await Assert.That(Area(source)).IsEqualTo(660 + spareArea).Within(1e-6);
        await Assert.That(source.GetFaceArea(first)).IsEqualTo(100d).Within(1e-7);
    }

    private static BrepFaceUse[] DetachedSides(Brep body, BrepFaceId face) => body.Shells.ToArray()
        .Single(shell => shell.Faces.ToArray().Any(use => use.Face == face)).Faces.ToArray();

    private static async Task CheckRoute(Brep sheet, BrepEdgeId edge, Point3d a, Point3d b, int count)
    {
        await Assert.That(sheet.GetRadialEdgeUses(edge).Length).IsEqualTo(count);
        await Assert.That(Joins(sheet, edge, a, b)).IsTrue();
    }

    private static bool Joins(Brep sheet, BrepEdgeId id, Point3d a, Point3d b)
    {
        var edge = sheet.GetEdge(id);
        var p = edge.Curve.Evaluate(edge.Interval.Min);
        var q = edge.Curve.Evaluate(edge.Interval.Max);
        return Near(p, a) && Near(q, b) || Near(p, b) && Near(q, a);
    }

    private static BrepEdgeId Pick(Brep sheet, BrepFaceId panel) => sheet.GetFaceEdgeIds(panel).Single(id =>
        sheet.IsLaminaEdge(id) && (Near(sheet.GetVertex(sheet.GetEdge(id).StartVertex!.Value).Point, Corner) ||
            Near(sheet.GetVertex(sheet.GetEdge(id).EndVertex!.Value).Point, Corner)));

    private static bool Near(Point3d a, Point3d b) => a.OffsetFrom(b).Length < 1e-9;

    private static double Area(Brep sheet) => Enumerable.Range(0, sheet.Faces.Length).Sum(i => sheet.GetFaceArea(new(i)));

    private static Brep FoldedPlate(double angleX, double widthX, double angleY, double widthY, Brep? floor = null)
    {
        var x = angleX * Math.PI / 180;
        var y = angleY * Math.PI / 180;
        floor ??= BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)),
            new(0, 0, 20, 20));
        var first = BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(new(20, 0, 0),
            new(Math.Cos(x), 0, Math.Sin(x)), new(0, 1, 0)), new(0, 0, widthX, 20));
        var second = BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(new(0, 20, 0),
            new(1, 0, 0), new(0, Math.Cos(y), Math.Sin(y))), new(0, 0, 20, widthY));
        return BrepStitcher.StitchAdvanced([floor, first, second], Brep.DefaultTolerance,
            new(SplitEdgesAtVertices: false)).Body;
    }
}
