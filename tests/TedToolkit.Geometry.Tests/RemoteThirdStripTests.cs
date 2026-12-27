// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Combines kernel-solidcore/src/surface_extend.rs::a_strip_meets_two_others_at_both_its_corners,
// a_part_apart_stays_apart_when_two_strips_meet and a_far_part_apart_does_not_stop_two_strips_meeting.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class RemoteThirdStripTests
{
    private const double A = Math.PI / 6;
    private const double B = Math.PI / 12;

    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_sew_each_end_only_in_the_picked_component(bool southFirst, bool spareFirst)
    {
        var spare = new BrepFaceId(spareFirst ? 0 : 4);
        var floor = new BrepFaceId(spareFirst ? 1 : 0);
        var middle = new BrepFaceId(floor.Index + 1);
        var north = new BrepFaceId(floor.Index + 2);
        var south = new BrepFaceId(floor.Index + 3);
        var shelf = Shelf(southFirst);
        var panels = Strips();
        var input = BrepStitcher.Compose(spareFirst ? [shelf, panels] : [panels, shelf], preserveRadialOrder: true);
        var boundary = input.GetFaceEdgeIds(spare);
        input = input.WithFaceMassAttribute(spare, new(17, .25))
            .WithEdgeMassAttribute(boundary[0], new(9, .125))
            .WithVertexMassAttribute(input.GetEdge(boundary[1]).StartVertex!.Value, new(3, .25));
        var gain = 25 * Math.Sin(A) / (2 * Math.Tan(B));
        var other = 64 * Math.Sin(B) / (2 * Math.Tan(A));
        await Assert.That(input.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(Area(input)).IsEqualTo(850d).Within(1e-6);

        var once = Extend(input, southFirst, portable: spareFirst);
        var twice = Extend(once, !southFirst, portable: !spareFirst);
        await Check(once, 1);
        await Check(twice, 2);
        var early = southFirst ? south : north;
        var oldJoint = Joint(once, early);
        var kept = Joint(twice, early);
        foreach (var id in new[] { middle, early })
            await Assert.That(RunsDown(twice, kept, id)).IsEqualTo(RunsDown(once, oldJoint, id));
        await Assert.That(Area(input)).IsEqualTo(850d).Within(1e-6);

        Brep Extend(Brep body, bool atSouth, bool portable)
        {
            var (a, b) = Ends(body, atSouth);
            if (!portable)
                return body.ExtendSheetCorner([a, b]);
            var inputRecord = BrepConverter.ToRecordWithRadialUses(body);
            var output = BrepOperations.ExtendSheetCorner(inputRecord, [b, a]);
            if (!output.Edges.All(e => e.Uses.HasValue))
                throw new InvalidOperationException("Missing portable radial uses.");
            return BrepConverter.ToKernel(output, validateTopology: true);
        }

        BrepEdgeId Joint(Brep body, BrepFaceId strip) =>
            body.GetFaceEdgeIds(middle).Intersect(body.GetFaceEdgeIds(strip)).Single();

        async Task Check(Brep body, int step)
        {
            await Assert.That(body.CheckTopology().Length).IsEqualTo(0);
            await Assert.That(body.Shells.Length).IsEqualTo(2);
            await Assert.That(body.Faces.Length).IsEqualTo(5);
            await Assert.That(body.Edges.Length).IsEqualTo(17);
            await Assert.That(body.Vertices.Length).IsEqualTo(14);
            await Assert.That(Area(body)).IsEqualTo(850 + step * (gain + other)).Within(1e-6);
            await Assert.That(body.GetFaceArea(floor)).IsEqualTo(400d).Within(1e-7);
            await Assert.That(body.GetFaceArea(middle)).IsEqualTo(100 + step * gain).Within(1e-7);
            await Assert.That(body.GetFaceEdgeIds(middle).Length).IsEqualTo(4 + step);
            await Assert.That(body.GetFaceArea(spare)).IsEqualTo(30d).Within(1e-7);
            for (var i = 0; i < 5; i++)
            {
                var original = input.GetFace(new(i));
                var retained = body.GetFace(new(i));
                await Assert.That(retained.MassAttribute).IsEqualTo(original.MassAttribute);
                var before = original.Plane ?? throw new InvalidOperationException("Missing source plane.");
                var after = retained.Plane ?? throw new InvalidOperationException("Missing continued plane.");
                await Assert.That(after.Origin).IsEqualTo(before.Origin);
                await Assert.That(after.AxisU).IsEqualTo(before.AxisU);
                await Assert.That(after.AxisV).IsEqualTo(before.AxisV);
                if (i == spare.Index || i == floor.Index)
                    await Assert.That(retained.Surface.ActiveSurfaceBounds).IsEqualTo(original.Surface.ActiveSurfaceBounds);
            }

            var rings = Enumerable.Range(0, body.Edges.Length).Select(i => body.GetRadialEdgeUses(new(i)).Length).ToArray();
            await Assert.That(rings.Count(n => n == 2)).IsEqualTo(3 + step);
            await Assert.That(rings.Count(n => n == 1)).IsEqualTo(14 - step);
            await Assert.That(Sides(body, spare).SequenceEqual(Sides(input, spare))).IsTrue();
            var saved = body.GetFaceEdgeIds(spare);
            await Assert.That(saved.Length).IsEqualTo(boundary.Length);
            for (var i = 0; i < saved.Length; i++)
            {
                var before = input.GetEdge(boundary[i]);
                var after = body.GetEdge(saved[i]);
                await Assert.That(after.Interval).IsEqualTo(before.Interval);
                await Assert.That(after.MassAttribute).IsEqualTo(before.MassAttribute);
                await Assert.That(body.GetVertex(after.StartVertex!.Value).MassAttribute)
                    .IsEqualTo(input.GetVertex(before.StartVertex!.Value).MassAttribute);
                await Assert.That(body.GetRadialEdgeUses(saved[i]).SequenceEqual(input.GetRadialEdgeUses(boundary[i]))).IsTrue();
                await Assert.That(Joins(body, saved[i], before.Curve.Evaluate(before.Interval.Min),
                    before.Curve.Evaluate(before.Interval.Max))).IsTrue();
            }
            foreach (var atSouth in new[] { true, false })
            {
                var strip = atSouth ? south : north;
                var closed = step == 2 || atSouth == southFirst;
                await Assert.That(body.GetFaceArea(strip)).IsEqualTo(160 + (closed ? other : 0)).Within(1e-7);
                if (!closed)
                    continue;
                var y = atSouth ? 0d : 20d;
                var sign = atSouth ? -1 : 1;
                var z = 8 * Math.Sin(B);
                var p = new Point3d(20 + z / Math.Tan(A), y + sign * 8 * Math.Cos(B), z);
                var q = new Point3d(20 + 5 * Math.Cos(A), y + sign * 2.5 / Math.Tan(B), 2.5);
                var joint = Joint(body, strip);
                await Assert.That(Joins(body, joint, new(20, y, 0), p)).IsTrue();
                await Assert.That(RunsDown(body, joint, middle) != RunsDown(body, joint, strip)).IsTrue();
                var split = body.GetFaceEdgeIds(middle).Single(id => Joins(body, id, p, q));
                await Assert.That(body.IsLaminaEdge(split)).IsTrue();
            }

            // Its edge lies exactly over the first new top rail. The second sew
            // must not introduce a split or a shared use there either.
            var x = 20 + 5 * Math.Cos(A);
            var line = body.GetFaceEdgeIds(middle).Single(id => body.ClosestPointOnEdge(id, new(x, southFirst ? -5 : 25, 2.5))
                is { Distance: < 1e-8 });
            var low = new Point3d(x, southFirst ? -8 : 22, 2.5);
            var high = low with { Y = low.Y + 6 };
            var ledge = saved.Single(id => Joins(body, id, low, high));
            await Assert.That(ledge).IsNotEqualTo(line);
            await Assert.That(body.IsLaminaEdge(ledge) && body.IsLaminaEdge(line)).IsTrue();
            await Assert.That(body.ClosestPointOnEdge(line, low) is { Distance: < 1e-8 }).IsTrue();
            await Assert.That(body.ClosestPointOnEdge(line, high) is { Distance: < 1e-8 }).IsTrue();
        }
    }

    [Test]
    public async Task Should_refuse_a_fifth_connected_panel_even_with_a_distant_spare()
    {
        var source = BrepStitcher.Compose([Strips(west: true), Distant()], preserveRadialOrder: true);
        var (a, b) = Ends(source, south: false);
        await Assert.That(source.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(() => source.ExtendSheetCorner([a, b])).Throws<NotSupportedException>();
        var record = BrepConverter.ToRecordWithRadialUses(source);
        await Assert.That(() => BrepOperations.ExtendSheetCorner(record, [b, a])).Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_refuse_a_wire_outside_the_four_face_component()
    {
        Brep wire = new([new(new(2e7, 0, 0)), new(new(2e7 + 10, 0, 0))],
            [new(new LineSegment3d(new(2e7, 0, 0), new(2e7 + 10, 0, 0)), new(0, 1), new(0), new(1))],
            [], [], [new(new(0), [], [new(0)])], [new(true, [new(0)])]);
        var body = BrepStitcher.Compose([wire, Strips()], preserveRadialOrder: true);
        var (a, b) = Ends(body, south: false);
        await Assert.That(body.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(() => body.ExtendSheetCorner([a, b])).Throws<NotSupportedException>();
    }

    private static BrepFaceUse[] Sides(Brep body, BrepFaceId id) => body.Shells.ToArray()
        .Single(s => s.Faces.ToArray().Any(use => use.Face == id)).Faces.ToArray();

    private static bool RunsDown(Brep body, BrepEdgeId edge, BrepFaceId face)
    {
        var use = body.GetRadialEdgeUses(edge).ToArray().Single(u => u.Face == face);
        var curve = body.GetEdge(edge);
        return use.IsUpper ^ body.GetFace(face).FirstSideIsReversed ^
            (curve.Curve.Evaluate(curve.Interval.Min).Z > curve.Curve.Evaluate(curve.Interval.Max).Z);
    }

    private static (BrepEdgeId, BrepEdgeId) Ends(Brep body, bool south)
    {
        var y = south ? 0d : 20d;
        return (Find(new(20 + 2.5 * Math.Cos(A), y, 1.25)),
            Find(new(20, y + (south ? -4 : 4) * Math.Cos(B), 4 * Math.Sin(B))));

        BrepEdgeId Find(Point3d p) => Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i))
            .Single(id => body.ClosestPointOnEdge(id, p) is { Distance: < 1e-8 });
    }

    private static bool Joins(Brep body, BrepEdgeId edge, Point3d a, Point3d b)
    {
        var entity = body.GetEdge(edge);
        var x = entity.Curve.Evaluate(entity.Interval.Min);
        var y = entity.Curve.Evaluate(entity.Interval.Max);
        return Near(x, a) && Near(y, b) || Near(x, b) && Near(y, a);

        static bool Near(Point3d x, Point3d y) => x.OffsetFrom(y).Length < 1e-8;
    }

    private static double Area(Brep body) => Enumerable.Range(0, body.Faces.Length).Sum(i => body.GetFaceArea(new(i)));

    private static Brep Shelf(bool south)
    {
        var x = 20 + 5 * Math.Cos(A);
        var y = south ? -8d : 22d;
        return BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(new(0, 0, 2.5), new(1, 0, 0), new(0, 1, 0)),
            new(x, y, x + 5, y + 6));
    }

    private static Brep Distant() => BrepPrimitives.CreatePlanarRectangle(
        new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)), new(2e7, 0, 2e7 + 10, 10));

    private static Brep Strips(bool west = false)
    {
        var panels = new List<Brep>
        {
            BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)), new(0, 0, 20, 20)),
            BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(new(20, 0, 0), new(Math.Cos(A), 0, Math.Sin(A)),
                new(0, 1, 0)), new(0, 0, 5, 20)),
            BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(new(0, 20, 0), new(1, 0, 0),
                new(0, Math.Cos(B), Math.Sin(B))), new(0, 0, 20, 8)),
            BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(new(20, 0, 0), new(-1, 0, 0),
                new(0, -Math.Cos(B), Math.Sin(B))), new(0, 0, 20, 8)),
        };
        if (west)
            panels.Add(BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(default,
                new(0, 1, 0), new(-Math.Cos(A), 0, Math.Sin(A))), new(0, 0, 20, 5)));
        var body = BrepStitcher.StitchAdvanced(panels.ToArray(), Brep.DefaultTolerance,
            new(SplitEdgesAtVertices: false)).Body;
        for (var i = 0; i < body.Faces.Length; i++)
            body = body.WithFaceMassAttribute(new(i), new(2 + i, .5));
        return body;
    }
}
