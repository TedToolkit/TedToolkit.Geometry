// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/tests/face_cvs.rs::an_edit_face_flattens_a_round_into_its_chamfer_and_the_ends_follow.

namespace TedToolkit.Geometry.Tests;

internal sealed class RoundOffsetFieldParityTests
{
    [Test]
    public async Task Should_flatten_a_quarter_round_while_holding_both_wall_rails()
    {
        const double radius = .5;
        var block = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        var middle = new Point3d(1, 0, 4);
        var front = new BrepEdgeId(Array.FindIndex(block.Edges.ToArray(), edge =>
            edge.Curve.Evaluate(edge.Interval.Evaluate(.5)).OffsetFrom(middle).Length < 1e-9));
        await Assert.That(ExactRoundBuilder.TryRoundEdges(block, [front], radius, out var rounded)).IsTrue();
        var body = rounded!.WithTolerance(1e-7);
        var round = new BrepFaceId(Array.FindIndex(body.Faces.ToArray(), face => face.SurfaceLabel is CylinderFaceLabel));
        var before = 24 - 2 * radius * radius * (1 - Math.PI / 4);
        await Assert.That(body.GetVolume(1e-7)).IsEqualTo(before).Within(1e-6);

        var net = body.GetFaceControlSurface(round);
        var acrossV = Enumerable.Range(0, net.ControlPointCountU).All(i =>
            Enumerable.Range(1, net.ControlPointCountV - 1).All(j => Math.Abs(At(i, j).X - At(i, 0).X) < 1e-9));
        var sections = acrossV ? net.ControlPointCountU : net.ControlPointCountV;
        var count = acrossV ? net.ControlPointCountV : net.ControlPointCountU;
        await Assert.That(count).IsGreaterThanOrEqualTo(3);

        var moves = new List<SurfaceControlPointOffset>();
        for (var i = 0; i < sections; i++)
        {
            var start = Point(i, 0);
            var end = Point(i, count - 1);
            for (var j = 1; j < count - 1; j++)
            {
                var t = (double)j / (count - 1);
                var q = Point(i, j);
                var offset = new Vector3d(start.X + t * (end.X - start.X) - q.X,
                    start.Y + t * (end.Y - start.Y) - q.Y, start.Z + t * (end.Z - start.Z) - q.Z);
                moves.Add(new(acrossV ? new(i, j) : new(j, i), offset));
            }
        }

        var held = acrossV
            ? new SurfaceOffsetLocks(MinimumV: SurfaceOffsetLock.G0, MaximumV: SurfaceOffsetLock.G0)
            : new SurfaceOffsetLocks(MinimumU: SurfaceOffsetLock.G0, MaximumU: SurfaceOffsetLock.G0);
        var field = body.CreateFaceOffsetField(round, moves.ToArray(), held);
        var result = body.WithFaceOffsetField(round, field);
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(result.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(result.GetVolume(1e-7)).IsEqualTo(23.75).Within(23.75e-6);
        await Assert.That(result.GetFace(round).SurfaceLabel).IsNull();
        await Assert.That(result.GetFace(round).NurbsForm.Weights.SequenceEqual(net.Weights)).IsTrue();
        await Assert.That(result.Faces.Length).IsEqualTo(body.Faces.Length);
        await Assert.That(result.Edges.Length).IsEqualTo(body.Edges.Length);
        await Assert.That(result.Vertices.Length).IsEqualTo(body.Vertices.Length);
        for (var i = 0; i < body.Faces.Length; i++)
        {
            var id = new BrepFaceId(i);
            var face = result.GetFace(id);
            var original = body.GetFace(id);
            await Assert.That(face.Loops.SequenceEqual(original.Loops)).IsTrue();
            if (id == round)
                continue;
            var support = face.NurbsForm;
            var prior = original.NurbsForm;
            await Assert.That(support.ControlPoints.SequenceEqual(prior.ControlPoints)).IsTrue();
            await Assert.That(support.KnotsU.SequenceEqual(prior.KnotsU)).IsTrue();
            await Assert.That(support.KnotsV.SequenceEqual(prior.KnotsV)).IsTrue();
            await Assert.That(support.Weights.SequenceEqual(prior.Weights)).IsTrue();
        }
        for (var i = 0; i < body.Edges.Length; i++)
            await Assert.That(result.GetRadialEdgeUses(new(i)).SequenceEqual(body.GetRadialEdgeUses(new(i)))).IsTrue();

        Point3d At(int u, int v) => net.ControlPoints[u * net.ControlPointCountV + v];
        Point3d Point(int section, int index) => acrossV ? At(section, index) : At(index, section);
    }
}
