// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts kernel-solidcore/src/surface_extend.rs::three_strips,
// a_strip_meets_two_others_at_both_its_corners and extending_at_each_other_refused (#31352).

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class BothSheetCornerParityTests
{
    private const double A = Math.PI / 6;
    private const double B = Math.PI / 12;

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_extend_the_split_strip_again_at_its_other_corner_in_either_order(bool southFirst)
    {
        var original = Strips();
        await Assert.That(original.IsOrientedSheet).IsTrue();
        await Assert.That(Area(original)).IsEqualTo(820d).Within(1e-6);
        var first = Corner(original, southFirst, portable: false);
        var saved = Joint(first, southFirst);
        var second = Corner(first, !southFirst, portable: true);
        await Assert.That(Area(original)).IsEqualTo(820d).Within(1e-6);
        var a = 25 * Math.Sin(A) / (2 * Math.Tan(B));
        var b = 64 * Math.Sin(B) / (2 * Math.Tan(A));
        foreach (var body in new[] { first, second })
        {
            var count = body == first ? 1 : 2;
            await Assert.That(body.CheckTopology().Length).IsEqualTo(0);
            await Assert.That(body.IsOrientedSheet).IsTrue();
            await Assert.That(body.Faces.Length).IsEqualTo(4);
            await Assert.That(body.Shells.Length).IsEqualTo(1);
            await Assert.That(body.Edges.Length).IsEqualTo(13);
            await Assert.That(body.Vertices.Length).IsEqualTo(10);
            await Assert.That(Area(body)).IsEqualTo(820 + count * (a + b)).Within(1e-6);
            await Assert.That(body.GetFaceArea(new(0))).IsEqualTo(400d).Within(1e-7);
            await Assert.That(body.GetFaceArea(new(1))).IsEqualTo(100 + count * a).Within(1e-7);
            await Assert.That(body.GetFaceEdgeIds(new(1)).Length).IsEqualTo(4 + count);
            for (var i = 0; i < 4; i++)
            {
                var before = original.GetFace(new(i));
                var after = body.GetFace(new(i));
                await Assert.That(after.MassAttribute).IsEqualTo(before.MassAttribute);
                var oldPlane = before.Plane ?? throw new InvalidOperationException("Missing source plane.");
                var kept = after.Plane ?? throw new InvalidOperationException("Missing continued plane.");
                await Assert.That(kept.Origin).IsEqualTo(oldPlane.Origin);
                await Assert.That(kept.AxisU).IsEqualTo(oldPlane.AxisU);
                await Assert.That(kept.AxisV).IsEqualTo(oldPlane.AxisV);
            }
            foreach (var south in new[] { false, true })
            {
                var strip = new BrepFaceId(south ? 3 : 2);
                var closed = count == 2 || south == southFirst;
                await Assert.That(body.GetFaceArea(strip)).IsEqualTo(160 + (closed ? b : 0)).Within(1e-7);
                await Assert.That(body.GetFaceEdgeIds(strip).Length).IsEqualTo(4);
                var seam = body.GetFaceEdgeIds(new(1)).Intersect(body.GetFaceEdgeIds(strip)).ToArray();
                await Assert.That(seam.Length).IsEqualTo(closed ? 1 : 0);
                if (closed)
                    await CheckMeeting(body, south);
            }
            var radial = Enumerable.Range(0, body.Edges.Length).Select(i => body.GetRadialEdgeUses(new(i)).Length).ToArray();
            await Assert.That(radial.Count(n => n == 2)).IsEqualTo(3 + count);
            await Assert.That(radial.Count(n => n == 1)).IsEqualTo(10 - count);
        }

        // The first cut survives the second operation in the same charts.
        var retained = Joint(second, southFirst);
        foreach (var i in new[] { 1, southFirst ? 3 : 2 })
        {
            var oldUse = first.GetRadialEdgeUses(saved).ToArray().Single(u => u.Face.Index == i);
            var newUse = second.GetRadialEdgeUses(retained).ToArray().Single(u => u.Face.Index == i);
            await Assert.That(Against(first, oldUse)).IsEqualTo(Against(second, newUse));
        }
        var twice = Corner(Corner(original, southFirst, portable: true), !southFirst, portable: false);
        await Assert.That(Area(twice)).IsEqualTo(820 + 2 * (a + b)).Within(1e-6);
        await CheckMeeting(twice, southFirst);
        await CheckMeeting(twice, !southFirst);
    }

    [Test]
    public async Task Should_refuse_a_fourth_face_attached_along_the_rail_that_would_have_to_grow()
    {
        var source = Strips(topped: true);
        var (a, b) = Ends(source, south: false);
        await Assert.That(source.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(Area(source)).IsEqualTo(720d).Within(1e-6);
        await Assert.That(() => source.ExtendSheetCorner([a, b])).Throws<NotSupportedException>();
        var input = BrepConverter.ToRecordWithRadialUses(source);
        await Assert.That(() => BrepOperations.ExtendSheetCorner(input, [b, a])).Throws<NotSupportedException>();
        await Assert.That(source.GetFace(new(1)).Loops.Length).IsEqualTo(1);
        await Assert.That(source.GetFaceEdgeIds(new(1)).Length).IsEqualTo(4);
    }

    private static Brep Corner(Brep source, bool south, bool portable)
    {
        var (a, b) = Ends(source, south);
        if (!portable)
            return source.ExtendSheetCorner([a, b]);
        var record = BrepConverter.ToRecordWithRadialUses(source);
        var extended = BrepOperations.ExtendSheetCorner(record, [b, a]);
        return BrepConverter.ToKernel(extended, validateTopology: true);
    }

    private static (BrepEdgeId, BrepEdgeId) Ends(Brep sheet, bool south)
    {
        var end = south ? 0d : 20d;
        var sign = south ? -1 : 1;
        return (Find(sheet, new(20 + 2.5 * Math.Cos(A), end, 1.25)),
            Find(sheet, new(20, end + sign * 4 * Math.Cos(B), 4 * Math.Sin(B))));
    }

    private static BrepEdgeId Joint(Brep body, bool south) =>
        body.GetFaceEdgeIds(new(1)).Intersect(body.GetFaceEdgeIds(new(south ? 3 : 2))).Single();

    private static async Task CheckMeeting(Brep body, bool south)
    {
        var y = south ? 0d : 20d;
        var sign = south ? -1 : 1;
        var z = 8 * Math.Sin(B);
        var p = new Point3d(20 + z / Math.Tan(A), y + sign * 8 * Math.Cos(B), z);
        var q = new Point3d(20 + 5 * Math.Cos(A), y + sign * 2.5 / Math.Tan(B), 2.5);
        var shared = Joint(body, south);
        var uses = body.GetRadialEdgeUses(shared).ToArray();
        await Assert.That(uses.Length).IsEqualTo(2);
        await Assert.That(Against(body, uses[0]) != Against(body, uses[1])).IsTrue();
        await Assert.That(Joins(body, shared, new(20, y, 0), p)).IsTrue();
        var split = body.GetFaceEdgeIds(new(1)).Single(id => Joins(body, id, p, q));
        await Assert.That(body.IsLaminaEdge(split)).IsTrue();
        await Assert.That(body.GetRadialEdgeUses(split).ToArray().Single().Face).IsEqualTo(new BrepFaceId(1));
    }

    private static bool Against(Brep body, BrepEdgeUseReference use)
    {
        var edge = body.GetLoop(body.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
        var start = body.GetEdge(edge.Edge!.Value);
        var from = start.Curve.Evaluate(start.Interval.Min);
        var to = start.Curve.Evaluate(start.Interval.Max);
        return use.IsUpper ^ body.GetFace(use.Face).FirstSideIsReversed ^ (from.Z > to.Z);
    }

    private static bool Joins(Brep sheet, BrepEdgeId id, Point3d a, Point3d b)
    {
        var edge = sheet.GetEdge(id);
        var p = edge.Curve.Evaluate(edge.Interval.Min);
        var q = edge.Curve.Evaluate(edge.Interval.Max);
        return Near(p, a) && Near(q, b) || Near(p, b) && Near(q, a);
    }

    private static BrepEdgeId Find(Brep sheet, Point3d at) => Enumerable.Range(0, sheet.Edges.Length)
        .Select(i => new BrepEdgeId(i)).Single(id => sheet.ClosestPointOnEdge(id, at) is { Distance: < 1e-8 });

    private static bool Near(Point3d a, Point3d b) => a.OffsetFrom(b).Length < 1e-9;

    private static double Area(Brep sheet) => Enumerable.Range(0, sheet.Faces.Length).Sum(i => sheet.GetFaceArea(new(i)));

    private static Brep Strips(bool topped = false)
    {
        var floor = BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)),
            new(0, 0, 20, 20));
        var run = new Vector3d(Math.Cos(A), 0, Math.Sin(A));
        var middle = BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(new(20, 0, 0), run, new(0, 1, 0)),
            new(0, 0, 5, 20));
        var north = BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(new(0, 20, 0),
            new(1, 0, 0), new(0, Math.Cos(B), Math.Sin(B))), new(0, 0, 20, 8));
        // A three-unit continuation along the top of the middle wall shares
        // its far rail, unlike the second 15-degree strip along the floor.
        var extra = topped
            ? BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(new(20 + 5 * Math.Cos(A), 0, 2.5),
                run, new(0, 1, 0)), new(0, 0, 3, 20))
            : BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(new(20, 0, 0), new(-1, 0, 0),
                new(0, -Math.Cos(B), Math.Sin(B))), new(0, 0, 20, 8));
        var assembly = BrepStitcher.StitchAdvanced([floor, middle, north, extra], Brep.DefaultTolerance,
            new(SplitEdgesAtVertices: false)).Body;
        for (var i = 0; i < 4; i++)
            assembly = assembly.WithFaceMassAttribute(new(i), new(i + 2, .5));
        return assembly;
    }
}
