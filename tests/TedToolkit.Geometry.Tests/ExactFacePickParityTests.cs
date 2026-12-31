// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/tests/measure.rs::a_face_point_clear_of_edges_keeps_the_margin_from_the_exact_edges,
// a_face_point_clear_of_edges_keeps_no_margin_from_a_seam and SolidCraft doc/src/name_lookup.rs's ring.

namespace TedToolkit.Geometry.Tests;

internal sealed class ExactFacePickParityTests
{
    [Test]
    public async Task Should_preserve_clear_picks_and_push_past_the_two_independent_box_walls()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 40, 30, .5);
        var top = body.FindFace(new(20, 15, .5))!.Value;
        var side = body.FindFace(new(40, 15, .25))!.Value;
        await Check(top, new(20, 15, .5), new(20, 15, .5));
        await Check(top, new(12, 7, 9), new(12, 7, .5));
        await Check(top, new(45, 15, .5), new(39, 15, .5));
        await Check(top, new(45, 35, .5), new(39, 29, .5));
        await Check(top, new(45, 29.5, .5), new(39, 29, .5));
        await Check(side, new(40, 15, 3), new(40, 15, .375));

        foreach (var invalid in new[] { 0, -1, double.NaN, double.PositiveInfinity })
            await Assert.That(() => body.TryGetFacePointClearOfEdges(top, default, invalid, out _))
                .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => body.TryGetFacePointClearOfEdges(new(6), default, 1, out _))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => body.TryGetFacePointClearOfEdges(top, new(double.NaN, 0, 0), 1, out _))
            .Throws<ArgumentException>();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((6, 12, 8));

        async Task Check(BrepFaceId face, Point3d near, Point3d expected)
        {
            await Assert.That(body.TryGetFacePointClearOfEdges(face, near, 1, out var answer)).IsTrue();
            await Assert.That(answer.OffsetFrom(expected).Length).IsLessThan(1e-9);
        }
    }

    [Test]
    public async Task Should_take_no_margin_from_the_cylindrical_seam()
    {
        var body = BrepPrimitives.CreateCylinder(Frame3d.Identity, 5, 10);
        var side = body.FindFace(new(0, 5, 5))!.Value;
        await Assert.That(body.GetFaceEdgeIds(side).Count(edge => body.IsFaceOnBothSidesOfEdge(side, edge))).IsEqualTo(1);
        for (var k = 0; k < 64; k++)
        {
            var (sin, cos) = Math.SinCos(k * Math.Tau / 64);
            var near = new Point3d(5 * cos, 5 * sin, 5);
            await Assert.That(body.TryGetFacePointClearOfEdges(side, near, 1, out var point)).IsTrue();
            await Assert.That(point.OffsetFrom(near).Length).IsLessThan(1e-9);
        }
        await Assert.That(body.TryGetFacePointClearOfEdges(side, new(5, 0, 9.5), 1, out var picked)).IsTrue();
        await Assert.That(picked.X).IsEqualTo(5d).Within(1e-6);
        await Assert.That(picked.Y).IsEqualTo(0d).Within(1e-6);
        await Assert.That(picked.Z).IsGreaterThanOrEqualTo(8.875);
        await Assert.That(picked.Z).IsLessThanOrEqualTo(9d);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((3, 3, 2));
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_land_on_the_exact_top_of_a_bored_cylinder_clear_of_the_inner_rim(bool inclined)
    {
        // name_lookup.rs::a_pick_in_a_bore_comes_back_on_the_ring_face_clear_of_its_exact_rim.
        var frame = Frame3d.Identity;
        if (inclined)
        {
            var x = new Vector3d(2, 1, -2).Scale(1d / 3);
            var y = new Vector3d(-2, 2, -1).Scale(1d / 3);
            await Assert.That(Frame3d.TryCreate(default, x, y, out frame)).IsTrue();
        }
        var stock = BrepPrimitives.CreateCylinder(frame, 100, 10);
        var cutter = BrepPrimitives.CreateCylinder(frame.Translate(frame.ZAxis.Scale(-1)), 70, 12);
        var body = Brep.Boolean(stock, cutter, BrepBooleanOperation.Difference);
        var axis = frame.Origin.Along(frame.ZAxis, 10);
        var wall = body.FindFace(axis.Along(frame.XAxis, 85))!.Value;
        var rims = body.GetFaceEdgeIds(wall);
        await Assert.That(rims.Length).IsEqualTo(2);
        // FaceHit::pick_point calls the geometry query with four model pick tolerances.
        var reach = 4 * double.Hypot(200 * Math.Sqrt(2), 10) * .001;
        for (var k = 0; k < 16; k++)
        {
            var (sin, cos) = Math.SinCos(k * Math.Tau / 16);
            var radial = frame.XAxis.Scale(cos).Add(frame.YAxis.Scale(sin));
            var near = axis.Along(radial, 69);
            await Assert.That(body.TryGetFacePointClearOfEdges(wall, near, reach, out var point)).IsTrue();
            await Assert.That(body.FindFace(point)!.Value).IsEqualTo(wall);
            await Assert.That(body.ClosestPointOnFace(wall, point)!.Value.Distance).IsLessThan(1e-9);
            var gap = rims.Min(edge => body.ClosestPointOnEdge(edge, point)!.Value.Distance);
            await Assert.That(gap).IsGreaterThanOrEqualTo(reach);
            await Assert.That(point.OffsetFrom(axis.Along(radial, 70 + reach)).Length).IsLessThanOrEqualTo(reach / 4);
        }
    }
}
