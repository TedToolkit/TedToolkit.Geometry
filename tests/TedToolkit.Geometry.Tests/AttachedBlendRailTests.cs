// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the distinct-body classification regressions and replays the archived box rail crossing.

namespace TedToolkit.Geometry.Tests;

internal sealed class AttachedBlendRailTests
{
    [Test]
    public async Task Should_solve_a_crossing_with_equal_face_indices_on_two_different_bodies()
    {
        var first = Sheet(new(0, 0, 1), new(0, 1, 0));
        var second = Sheet(default, new(0, 0, 1));
        var id = EdgeAt(first, new(0, 1, 1));
        var side = first.GetRadialEdgeUses(id)[0];
        var face = new BrepFaceId(0);
        await Assert.That(side.Face).IsEqualTo(face);
        var r = .18 / Math.Sqrt(2);
        await Assert.That(first.TrySolveBlendRailCrossing(side, face, -r, -r, out _)).IsFalse();
        await Assert.That(first.TrySolveBlendRailCrossing(side, second, face, -r, -r, out var attached)).IsTrue();
        await Assert.That(attached!.FirstBody == first && attached.SecondBody == second).IsTrue();
        var contacts = attached.Crossing.Contacts;
        var goldens = await SolidCoreReference.ReadObservations("blend_rail_crossings", "TEDTOOLKIT_BLEND_RAIL_CROSSINGS_REFERENCE");
        var expected = goldens["box-top-start"];
        await Matches(contacts.First.Point, 1);
        await Matches(contacts.Second.Point, 4);
        await Matches(contacts.OffsetCenter, 7);
        foreach (var (owner, contact) in new[] { (attached.FirstBody, contacts.First), (attached.SecondBody, contacts.Second) })
        {
            var uv = contact.Parameters;
            var actual = owner.GetFace(contact.Face).Surface.Evaluate(uv.X, uv.Y);
            await Assert.That(actual.OffsetFrom(contact.Point).Length).IsLessThan(1e-6);
        }

        async Task Matches(Point3d actual, int i) =>
            await Assert.That(actual.OffsetFrom(new(expected[i], expected[i + 1], expected[i + 2])).Length).IsLessThan(1e-6);
    }

    [Test]
    public async Task Should_classify_the_actual_rail_and_return_boundaries_in_the_face_owner()
    {
        var target = Sheet(new(0, 0, 1), new(0, 1, 0));
        var pseudo = Sheet(new(0, 1, 1), new(0, 1, 0));
        var rail = EdgeAt(pseudo, new(1.5, 1, 1));
        var face = new BrepFaceId(0);
        await Assert.That(target.TryClassifyBlendRail(face, pseudo, rail, out var classified)).IsTrue();
        await Assert.That(classified!.RailBody == pseudo && classified.Rail == rail).IsTrue();
        await Assert.That(classified.SupportBody == target && classified.Support == face).IsTrue();
        var intervals = classified.Classification.Intervals.ToArray();
        await Assert.That(intervals.All(p => p.Midpoint.Classification.Location == BrepFacePointLocation.Interior)).IsTrue();
        var end1 = intervals[0].Start.Classification.Edge!.Value;
        var end2 = intervals[^1].End.Classification.Edge!.Value;
        await Assert.That(new[] { end1, end2 }.ToHashSet().SetEquals([EdgeAt(target, new(0, 1, 1)), EdgeAt(target, new(3, 1, 1))])).IsTrue();
        await Assert.That(target.TryClassifyBlendRail(face, target, rail, out var local)).IsTrue();
        await Assert.That(local!.Classification.Intervals[0].Midpoint.Classification.Location).IsEqualTo(BrepFacePointLocation.Edge);
        using var cancelled = new CancellationTokenSource();
        cancelled.Cancel();
        await Assert.That(() => target.TryClassifyBlendRail(face, pseudo, rail, out _, cancellationToken: cancelled.Token)).Throws<OperationCanceledException>();
    }

    private static Brep Sheet(Point3d origin, Vector3d y) =>
        BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(origin, new(1, 0, 0), y), new(0, 0, 3, 2));

    private static BrepEdgeId EdgeAt(Brep body, Point3d midpoint) =>
        Enumerable.Range(0, body.Edges.Length).Select(index => new BrepEdgeId(index)).Single(id =>
        {
            var edge = body.GetEdge(id);
            return edge.Curve.Evaluate(edge.Interval.Evaluate(.5)).OffsetFrom(midpoint).Length < 1e-9;
        });
}
