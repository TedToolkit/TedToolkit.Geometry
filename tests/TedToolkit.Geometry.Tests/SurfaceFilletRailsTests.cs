// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises session/surface.rs on constructed rails, with and without a second base arena.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceFilletRailsTests
{
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_imprint_each_rail_in_its_originating_face_and_publish_the_two_final_bases(bool separate)
    {
        var first = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 20, 30);
        await Assert.That(Frame3d.TryCreate(new(10, 0, 0), new(0, 1, 0), new(-1, 0, 0), out var frame)).IsTrue();
        var second = separate ? BrepPrimitives.CreateBox(frame, 10, 20, 30) : first;
        var guide = first.ClosestEdgeTo(new(0, 0, 15))!.Value.Edge!.Value;
        await Assert.That(BrepOperations.TryRoundSelectedEdges(BrepConverter.ToRecordWithRadialUses(first),
            [new(guide, .5)], out var made, out var built)).IsTrue();
        var fillet = BrepConverter.ToKernel(made!, validateTopology: true);
        var face = built.Single();
        var firstPoint = new Point3d(0, .5, 15);
        var secondPoint = new Point3d(.5, 0, 15);
        var firstSupport = first.FindFace(firstPoint)!.Value;
        var secondSupport = second.FindFace(secondPoint)!.Value;
        await Assert.That(firstSupport == secondSupport).IsEqualTo(separate);
        var boundary = fillet.GetFaceEdgeIds(face).ToArray();
        var a = RailAt(firstPoint);
        var b = RailAt(secondPoint);
        await Assert.That(first.TryInsertSurfaceFilletRails(firstSupport, second, secondSupport, fillet, face, a, b,
            out var result)).IsTrue();
        await Assert.That(ReferenceEquals(result!.FirstBase, result.SecondBase)).IsEqualTo(!separate);
        await Assert.That(result.FirstBase.Faces.Length).IsEqualTo(separate ? 7 : 8);
        await Assert.That(result.SecondBase.Faces.Length).IsEqualTo(separate ? 7 : 8);
        foreach (var (body, rail, midpoint, owner) in new[]
                 {
                     (result.FirstBase, result.FirstRail, firstPoint, firstSupport),
                     (result.SecondBase, result.SecondRail, secondPoint, secondSupport),
                 })
        {
            var edge = body.GetEdge(rail);
            await Assert.That(edge.Curve.Evaluate(edge.Interval.Midpoint).OffsetFrom(midpoint).Length).IsLessThan(1e-7);
            await Assert.That(body.GetRadialEdgeUses(rail).ToArray().Any(use => use.Face == owner)).IsTrue();
            await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            await Assert.That(body.GetVolume()).IsEqualTo(6000).Within(1e-5);
        }

        var wrong = second.FindFace(new Point3d(5, 5, 30))!.Value;
        await Assert.That(first.TryInsertSurfaceFilletRails(firstSupport, second, wrong, fillet, face, a, b, out var refused)).IsFalse();
        await Assert.That(refused).IsNull();
        var arcs = boundary.Where(id => id != a && id != b).OrderBy(id =>
            fillet.GetEdge(id).Curve.Evaluate(fillet.GetEdge(id).Interval.Midpoint).Z).ToArray();
        var endArc = arcs[0];
        var bottom = first.FindFace(new(5, 5, 0))!.Value;
        var top = second.FindFace(new(5, 5, 30))!.Value;
        await Assert.That(first.TryInsertSurfaceFilletRails(bottom, second, top, fillet, face, endArc, arcs[1],
            out var sections)).IsFalse();
        await Assert.That(sections).IsNull();
        await Assert.That(first.TryInsertSurfaceFilletRails(firstSupport, second, secondSupport, fillet, face, a, endArc,
            out var adjacent)).IsFalse();
        await Assert.That(adjacent).IsNull();
        await Assert.That((first.Faces.Length, second.Faces.Length)).IsEqualTo((6, 6));

        BrepEdgeId RailAt(Point3d point) => boundary.Single(id =>
        {
            var edge = fillet.GetEdge(id);
            return edge.Curve.Evaluate(edge.Interval.Midpoint).OffsetFrom(point).Length < 1e-8;
        });
    }
}