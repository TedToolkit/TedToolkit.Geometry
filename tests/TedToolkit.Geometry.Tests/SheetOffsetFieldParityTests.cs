// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/tests/face_cvs.rs::an_offset_field_bulges_a_spline_wall_in_place_and_leaves_its_edges,
// an_edit_face_widens_a_cylinder_s_top_and_the_cap_follows and the rim refusal.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class SheetOffsetFieldParityTests
{
    private static readonly BrepFaceId Wall = new(0);

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_replay_the_interior_bump_on_a_retuned_sheet_without_replacing_its_border(bool reverse)
    {
        var patch = Panel(0);
        var authored = Sheet(patch);
        var field = authored.CreateFaceOffsetField(Wall, [new(new(1, 2), new(0, -.4, .1))],
            SurfaceOffsetLocks.All(SurfaceOffsetLock.G0));
        var upstream = patch.InsertKnotU(.3).ElevateDegreeV(4).Reparameterize(new(2, -1, 7, 3));
        var selected = reverse ? BrepStitcher.FlipFaces(Sheet(upstream.SwapUV()), [Wall]) : Sheet(upstream);
        var before = selected.GetFace(Wall);
        var edited = selected.WithFaceOffsetField(Wall, field);
        var face = edited.GetFace(Wall);
        var support = face.NurbsForm;
        await Assert.That(field.IsOnNet(upstream)).IsFalse();
        await Assert.That(face.FirstSideIsReversed).IsEqualTo(before.FirstSideIsReversed);
        await Assert.That(face.Loops.SequenceEqual(before.Loops)).IsTrue();
        await Assert.That(support.ActiveSurfaceBounds).IsEqualTo(upstream.ActiveSurfaceBounds);
        await Assert.That(support.ControlPointCountU).IsEqualTo(5);
        await Assert.That(support.DegreeV).IsEqualTo(4);
        await Assert.That(upstream.GetMovedSides(support)).IsEqualTo(SurfaceBoundarySides.None);
        for (var i = 0; i < selected.Edges.Length; i++)
            await Assert.That(edited.Edges[i].Curve).IsSameReferenceAs(selected.Edges[i].Curve);
        foreach (var s in new[] { .2, .5, .75 })
            foreach (var t in new[] { .1, .65, .9 })
            {
                var u = 2 + 5 * s;
                var v = -1 + 4 * t;
                var factor = 3 * s * (1 - s) * (1 - s) * (3 * t * t * (1 - t));
                var expected = upstream.Evaluate(u, v).Along(new(0, -.4, .1), factor);
                await Assert.That(support.Evaluate(u, v).OffsetFrom(expected).Length).IsLessThan(1e-10);
            }
        await Assert.That(authored.GetFaceControlSurface(Wall).ControlPoints[6]).IsEqualTo(patch.ControlPoints[6]);
    }

    [Test]
    public async Task Should_refuse_changed_dimensions_only_if_the_field_moves_an_actual_side()
    {
        var patch = Panel(0);
        var original = Sheet(patch);
        var boundary = original.CreateFaceOffsetField(Wall, [new(new(0, 1), new(0, 0, 2))]);
        var larger = Sheet(patch.InsertKnotV(.65));
        // The current face already has the extra column, so this replay can name its boundary.
        var replayed = larger.WithFaceOffsetField(Wall, boundary).GetFaceControlSurface(Wall);
        await Assert.That(replayed.ControlPointCountV).IsEqualTo(5);
        await Assert.That(replayed.Evaluate(0, .5).Z).IsEqualTo(.75).Within(1e-12);

        // In the other direction the field itself would add a column to the current net.
        var refined = larger.CreateFaceOffsetField(Wall, [new(new(0, 1), new(0, 0, 2))]);
        await Assert.That(() => original.WithFaceOffsetField(Wall, refined)).Throws<NotSupportedException>()
            .WithMessageMatching("*changed size*");
        var supported = original.WithFaceOffsetField(Wall, boundary);
        await Assert.That(supported.GetFaceControlSurface(Wall).ControlPoints[1].Z).IsEqualTo(2d);
        await Assert.That(original.GetFaceControlSurface(Wall).ControlPoints[1].Z).IsEqualTo(0d);
        await Assert.That(() => original.CreateFaceOffsetField(Wall, [new(new(0, 1), new(0, 0, 2))],
            new(MinimumU: SurfaceOffsetLock.G0))).Throws<ArgumentException>();
        await Assert.That(() => original.CreateFaceOffsetField(new(2), [])).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_carry_a_changed_side_to_its_sewn_neighbor_and_name_an_incompatible_seam()
    {
        var low = Panel(0);
        var high = Panel(3).Reparameterize(new(0, 2, 1, 7));
        var body = BrepStitcher.IntoShell([Sheet(low), Sheet(high)], 1e-7).Body;
        var which = FindLower(body);
        var peer = new BrepFaceId(1 - which.Index);
        var original = body.GetControlSeams().Single();
        var field = body.CreateFaceOffsetField(which, [new(new(3, 2), new(0, 0, .5))]);
        var changed = body.WithFaceOffsetField(which, field);
        var seam = changed.GetControlSeams().Single();
        await Assert.That(seam.Edge).IsEqualTo(original.Edge);
        await Assert.That(seam.Match.Mismatch).IsNull();
        await Assert.That(changed.GetFace(which).NurbsForm.ControlPoints[14].Z).IsEqualTo(.5);
        await Assert.That(changed.GetFace(peer).NurbsForm.ControlPoints[2].Z).IsEqualTo(.5);
        await Assert.That(changed.GetRadialEdgeUses(seam.Edge).SequenceEqual(body.GetRadialEdgeUses(seam.Edge))).IsTrue();
        await Assert.That(body.GetFace(peer).NurbsForm.ControlPoints[2].Z).IsEqualTo(0d);

        var unequal = BrepStitcher.IntoShell([Sheet(low), Sheet(high.InsertKnotV(4.5))], 1e-7).Body;
        var lower = FindLower(unequal);
        await Assert.That(() => unequal.WithFaceOffsetField(lower, field)).Throws<BrepControlSeamMismatchException>();
        var held = unequal.CreateFaceOffsetField(lower, [new(new(1, 1), new(0, 0, .5))], SurfaceOffsetLocks.All(SurfaceOffsetLock.G0));
        var interior = unequal.WithFaceOffsetField(lower, held);
        await Assert.That(interior.GetFace(new(1 - lower.Index))).IsSameReferenceAs(unequal.GetFace(new(1 - lower.Index)));
        await Assert.That(interior.GetEdge(unequal.GetControlSeams().Single().Edge).Curve)
            .IsSameReferenceAs(unequal.GetEdge(unequal.GetControlSeams().Single().Edge).Curve);

        static BrepFaceId FindLower(Brep shell) =>
            new(Enumerable.Range(0, shell.Faces.Length).Single(i => shell.Faces[i].NurbsForm.ControlPoints[0].Y == 0));
    }

    [Test]
    public async Task Should_widen_the_radius_two_cylinder_to_three_through_the_portable_record_and_keep_the_cap_planar()
    {
        var body = BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 5).WithTolerance(1e-7);
        var before = BrepConverter.ToRecordWithRadialUses(body);
        var support = body.GetFaceControlSurface(Wall);
        var moves = new List<SurfaceControlPointOffset>();
        for (var i = 0; i < support.ControlPoints.Length; i++)
        {
            var point = support.ControlPoints[i];
            if (Math.Abs(point.Z - 5) < 1e-9)
                moves.Add(new(new(i / support.ControlPointCountV, i % support.ControlPointCountV), new(.5 * point.X, .5 * point.Y, 0)));
        }
        await Assert.That(moves.Count).IsGreaterThanOrEqualTo(3);
        var field = BrepOperations.CreateFaceOffsetField(before, Wall, moves.ToArray());
        var saved = new SplineOffsetField(field.DegreeU, field.DegreeV, field.KnotsU, field.KnotsV, field.Vectors);
        var after = BrepConverter.ToKernel(BrepOperations.ApplyFaceOffsetField(before, Wall, saved));
        await Assert.That(after.IsManifoldSolid).IsTrue();
        await Assert.That(after.GetFace(Wall).SurfaceLabel).IsNull();
        await Assert.That(after.GetFace(Wall).FirstSideIsReversed).IsEqualTo(body.GetFace(Wall).FirstSideIsReversed);
        await Assert.That(after.GetFace(Wall).NurbsForm.Weights.SequenceEqual(support.Weights)).IsTrue();
        await Assert.That(after.Faces.Length).IsEqualTo(body.Faces.Length);
        await Assert.That(after.Edges.Length).IsEqualTo(body.Edges.Length);
        await Assert.That(after.Vertices.Length).IsEqualTo(body.Vertices.Length);
        for (var i = 0; i < body.Edges.Length; i++)
            await Assert.That(after.GetRadialEdgeUses(new(i)).SequenceEqual(body.GetRadialEdgeUses(new(i)))).IsTrue();
        foreach (var vertex in after.Vertices.ToArray())
        {
            var p = vertex.Point;
            var expected = Math.Abs(p.Z - 5) < 1e-9 ? 9d : 4d;
            await Assert.That(p.X * p.X + p.Y * p.Y).IsEqualTo(expected).Within(1e-8);
        }
        var volume = Math.PI * 5 * (4 + 6 + 9) / 3;
        await Assert.That(after.GetVolume(1e-7)).IsEqualTo(volume).Within(1e-6 * volume);
        await Assert.That(BrepConverter.ToKernel(before).GetFace(Wall).SurfaceLabel).IsNotNull();
    }

    [Test]
    public async Task Should_refuse_lifting_the_rim_off_its_planar_cap_and_keep_the_body_snapshot()
    {
        var tube = BrepPrimitives.CreateCylinder(default, 2, 5);
        var support = tube.GetFaceControlSurface(Wall);
        var moves = new List<SurfaceControlPointOffset>();
        for (var i = 0; i < support.ControlPoints.Length; i++)
        {
            var point = support.ControlPoints[i];
            if (Math.Abs(point.Z - 5) < 1e-9 && point.Y > 1)
                moves.Add(new(new(i / support.ControlPointCountV, i % support.ControlPointCountV), new(0, 0, 1)));
        }
        var field = tube.CreateFaceOffsetField(Wall, moves.ToArray());
        await Assert.That(() => tube.WithFaceOffsetField(Wall, field)).Throws<NotSupportedException>()
            .WithMessageMatching("*leaves the plane*");
        await Assert.That(tube.GetFaceControlSurface(Wall).ControlPoints.SequenceEqual(support.ControlPoints)).IsTrue();
        var changedBasis = support.InsertKnotU(.625 * support.DomainU.Start + .375 * support.DomainU.End);
        await Assert.That(() => tube.WithFaceOffsetField(Wall, changedBasis.CreateOffsetField([]))).Throws<ArgumentException>();
    }

    private static Brep Sheet(BSplineSurface support) => BrepPrimitives.CreateRectangularSplineSheet(support, null).WithTolerance(1e-7);

    private static BSplineSurface Panel(int station)
    {
        double[] knots = [0, 0, 0, 0, 1, 1, 1, 1];
        var controls = new Point3d[16];
        for (var i = 0; i < 4; i++)
            for (var j = 0; j < 4; j++)
                controls[i * 4 + j] = new(j, station + i, 0);
        return new(3, 3, controls, knots, knots);
    }
}
