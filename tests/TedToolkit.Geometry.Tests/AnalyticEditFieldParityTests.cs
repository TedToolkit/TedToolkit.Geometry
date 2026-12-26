// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/tests/analytic_cv_edit.rs and surface_cvs/field.rs::field_face.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class AnalyticEditFieldParityTests
{
    private static readonly BrepFaceId Face = new(0);

    [Test]
    public async Task Should_replay_the_sphere_interior_move_on_a_new_radius_and_keep_the_meridian()
    {
        var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity, 5);
        var before = sphere.GetFaceControlSurface(Face);
        await Assert.That(before.ControlPointCountU).IsEqualTo(9);
        await Assert.That(before.ControlPointCountV).IsEqualTo(5);
        await Assert.That(before.Weights.Length).IsEqualTo(45);
        var ties = before.GetTiedControlPoints();
        foreach (var v in new[] { 0, 4 })
            await Assert.That(ties.Any(group => group.SequenceEqual(
                Enumerable.Range(0, 9).Select(u => new SurfaceControlPointIndex(u, v))))).IsTrue();
        await Assert.That(ties.Any(group => group.Length == 2 && group.Contains(new(0, 2)) && group.Contains(new(8, 2)))).IsTrue();

        var field = sphere.CreateFaceOffsetField(Face, [new(new(4, 2), new(-1, 0, .5))],
            SurfaceOffsetLocks.All(SurfaceOffsetLock.G0));
        var moved = sphere.WithFaceOffsetField(Face, field);
        await CheckMove(sphere, moved, 1, [22], new(-6, 0, .5));
        await CheckPoint(Equator(moved), new(-6, 0, .5));
        await CheckPoint(Equator(sphere), new(-5, 0, 0));

        var larger = BrepPrimitives.CreateSphere(Frame3d.Identity, 6);
        var replay = larger.WithFaceOffsetField(Face, field);
        await CheckMove(larger, replay, 1, [22], new(-7, 0, .5));
        await CheckPoint(Equator(replay), new(-7, 0, .5));
        await CheckPoint(Equator(larger), new(-6, 0, 0));

        static Point3d Equator(Brep body)
        {
            var net = body.GetFaceControlSurface(Face);
            return net.Evaluate((net.DomainU.Start + net.DomainU.End) / 2, (net.DomainV.Start + net.DomainV.End) / 2);
        }
    }

    [Test]
    public async Task Should_follow_the_picked_torus_control_across_the_seam_through_a_portable_field()
    {
        var torus = BrepPrimitives.CreateTorus(Frame3d.Identity, 10, 3);
        var record = BrepConverter.ToRecordWithRadialUses(torus);
        var net = torus.GetFaceControlSurface(Face);
        await Assert.That(net.ControlPointCountU).IsEqualTo(9);
        await Assert.That(net.ControlPointCountV).IsEqualTo(9);
        await Assert.That(net.Weights.Length).IsEqualTo(81);
        var twin = net.GetTiedControlPoints().Single(group => group.Contains(new(0, 2)));
        await Assert.That(twin.Length).IsEqualTo(2);
        await Assert.That(twin.Contains(new(8, 2))).IsTrue();
        var field = BrepOperations.CreateFaceOffsetField(record, Face, [new(new(0, 2), new(0, 0, 1))]);
        var edited = BrepConverter.ToKernel(BrepOperations.ApplyFaceOffsetField(record, Face, field));
        await CheckMove(torus, edited, 2, [2, 74], new(10, 0, 4));
        await CheckPoint(Top(edited), new(10, 0, 4));
        // The two seams meet at a single vertex. After promotion the flux proof
        // must still certify the volume from the edited rational support.
        await Assert.That(edited.Vertices.Length).IsEqualTo(1);
        var verdict = edited.CheckOutwardSolid();
        await Assert.That(verdict.IsOutward).IsTrue();
        await Assert.That(verdict.Volume is { Lower: > 0 } volume && double.IsFinite(volume.Upper) &&
            volume.Upper >= volume.Lower).IsTrue();

        var original = BrepConverter.ToKernel(record);
        await CheckPoint(Top(original), new(10, 0, 3));
        await Assert.That(original.GetFace(Face).SurfaceLabel).IsNotNull();
        await Assert.That(original.GetFaceControlSurface(Face).ControlPoints.SequenceEqual(net.ControlPoints)).IsTrue();
        await Assert.That(original.GetFaceControlSurface(Face).Weights.SequenceEqual(net.Weights)).IsTrue();

        static Point3d Top(Brep body)
        {
            var net = body.GetFaceControlSurface(Face);
            return net.Evaluate(net.DomainU.Start, double.Lerp(net.DomainV.Start, net.DomainV.End, .25));
        }
    }

    [Test]
    public async Task Should_move_the_cone_apex_as_one_and_refuse_a_sphere_field_on_its_net()
    {
        var cone = BrepPrimitives.CreateCone(Frame3d.Identity, 5, 0, 8);
        var net = cone.GetFaceControlSurface(Face);
        await Assert.That(net.ControlPointCountU).IsEqualTo(9);
        await Assert.That(net.ControlPointCountV).IsEqualTo(2);
        var moved = cone.MoveFaceControlPoints(Face, [new(3, 1)], new(0, 0, 1));
        await CheckMove(cone, moved, 2, [1, 3, 5, 7, 9, 11, 13, 15, 17], new(0, 0, 9));
        var baseNet = cone.GetFace(new(1)).NurbsForm;
        var retained = moved.GetFace(new(1)).NurbsForm;
        await Assert.That(retained.ControlPointCountU).IsEqualTo(2);
        await Assert.That(retained.ControlPointCountV).IsEqualTo(2);
        await Assert.That(retained.ControlPoints.SequenceEqual(baseNet.ControlPoints)).IsTrue();
        foreach (var point in retained.ControlPoints.ToArray())
            await Assert.That(point.Z).IsEqualTo(0d);
        var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity, 5);
        var field = sphere.CreateFaceOffsetField(Face, [new(new(4, 2), new(0, 0, 1))]);
        await Assert.That(() => cone.WithFaceOffsetField(Face, field)).Throws<ArgumentException>();
        await CheckPoint(cone.GetFaceControlSurface(Face).ControlPoints[7], new(0, 0, 8));
    }

    private static async Task CheckMove(Brep source, Brep result, int edges, int[] moved, Point3d target)
    {
        var before = source.GetFaceControlSurface(Face);
        var after = result.GetFaceControlSurface(Face);
        await Assert.That(source.GetFace(Face).SurfaceLabel).IsNotNull();
        await Assert.That(result.GetFace(Face).SurfaceLabel).IsNull();
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(result.Edges.Length).IsEqualTo(edges);
        for (var i = 0; i < edges; i++)
        {
            await Assert.That(result.GetRadialEdgeUses(new(i)).Length).IsEqualTo(2);
            await Assert.That(result.GetRadialEdgeUses(new(i)).SequenceEqual(source.GetRadialEdgeUses(new(i)))).IsTrue();
        }
        await Assert.That(after.Weights.SequenceEqual(before.Weights)).IsTrue();
        await Assert.That(after.KnotsU.SequenceEqual(before.KnotsU)).IsTrue();
        await Assert.That(after.KnotsV.SequenceEqual(before.KnotsV)).IsTrue();
        await Assert.That(after.ControlPoints.Length).IsEqualTo(before.ControlPoints.Length);
        for (var i = 0; i < before.ControlPoints.Length; i++)
            await CheckPoint(after.ControlPoints[i], moved.Contains(i) ? target : before.ControlPoints[i]);
    }

    private static async Task CheckPoint(Point3d actual, Point3d expected) =>
        await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(1e-9);
}
