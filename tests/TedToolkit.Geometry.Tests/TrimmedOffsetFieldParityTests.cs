// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/surface_cvs/field.rs::{field_of_moves,field_face}
// and surface_cvs.rs::{spline_face,follow_and_splice,splice_judged,untrimmed_face}.
// The joined panels refine SheetOffsetFieldParityTests' fixture to isolate the trim gate.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class TrimmedOffsetFieldParityTests
{
    private static readonly BrepFaceId Lower = new(0);
    private static readonly BrepFaceId Upper = new(1);

    [Test]
    public async Task Should_read_the_whole_net_but_refuse_to_author_or_replay_on_a_clipped_spline_face()
    {
        var source = Panels(trim: true);
        var read = source.ReadFaceControlNet(Upper, 16);
        await Assert.That(read.EditRefusal == FaceControlNetEditRefusal.Trimmed).IsTrue();
        var sheet = read.Surface ?? throw new InvalidOperationException("Missing spline support.");
        await Assert.That(sheet.ControlPoints.Length).IsEqualTo(16);
        await Assert.That(sheet.DomainU.End).IsEqualTo(1d);
        // A move on a full support is valid even where the replay target
        // covers that control. Edit Face checks the loop before applying it.
        var field = Panels(trim: false).CreateFaceOffsetField(Upper, [new(new(1, 2), new(0, 0, .5))]);
        await Assert.That(field.IsOnNet(sheet)).IsTrue();
        await Assert.That(() => source.CreateFaceOffsetField(Upper, [new(new(1, 2), new(0, 0, .5))]))
            .Throws<NotSupportedException>();
        await Assert.That(() => source.WithFaceOffsetField(Upper, field)).Throws<NotSupportedException>();
        var record = BrepConverter.ToRecordWithRadialUses(source);
        await Assert.That(() => BrepOperations.ApplyFaceOffsetField(record, Upper, field)).Throws<NotSupportedException>();
        await Assert.That(source.GetFace(Upper).NurbsForm.ControlPoints[6].Z).IsEqualTo(.25);
    }

    [Test]
    public async Task Should_refuse_a_moving_shared_edge_only_when_the_far_trim_removes_the_neighbours_net()
    {
        var whole = Panels(trim: false);
        var cropped = Panels(trim: true);
        var seam = whole.GetControlSeams().Single();
        await Assert.That(seam.Match.Mismatch).IsNull();
        await Assert.That(cropped.GetControlSeams().Length).IsEqualTo(0);
        var edge = cropped.GetFaceEdgeIds(Lower).ToArray()
            .Single(id => cropped.GetRadialEdgeUses(id).Length == 2);
        var uses = cropped.GetRadialEdgeUses(edge).ToArray();
        await Assert.That(uses.Select(use => use.Face).ToHashSet().SetEquals([Lower, Upper])).IsTrue();

        // U=1 on the lower panel and U=0 on the upper panel share all
        // four stations even when the far side of the upper panel is cut.
        var record = BrepConverter.ToRecordWithRadialUses(cropped);
        var field = BrepOperations.CreateFaceOffsetField(record, Lower, [new(new(3, 1), new(0, 0, .5))]);
        var prior = cropped.GetEdge(edge).Curve;
        var upper = cropped.GetFace(Upper);
        await Assert.That(field.IsOnNet(cropped.GetFaceControlSurface(Lower))).IsTrue();
        await Assert.That(() => cropped.WithFaceOffsetField(Lower, field)).Throws<NotSupportedException>()
            .WithMessageMatching("*planar or compatible spline*");
        await Assert.That(() => BrepOperations.ApplyFaceOffsetField(record, Lower, field)).Throws<NotSupportedException>()
            .WithMessageMatching("*planar or compatible spline*");
        await Assert.That(cropped.GetEdge(edge).Curve).IsSameReferenceAs(prior);
        await Assert.That(cropped.GetFace(Upper)).IsSameReferenceAs(upper);
        await Assert.That(cropped.GetRadialEdgeUses(edge).SequenceEqual(uses)).IsTrue();
        await Assert.That(cropped.GetFace(Lower).NurbsForm.ControlPoints[13].Z).IsEqualTo(0d);
        await Assert.That(cropped.GetFace(Upper).NurbsForm.ControlPoints[1].Z).IsEqualTo(0d);

        // Replay the very same field after restoring the missing half. The
        // changed seam stays one curve and its two radial uses keep their IDs.
        var followed = whole.WithFaceOffsetField(Lower, field);
        await Assert.That(followed.GetFace(Lower).NurbsForm.ControlPoints[13].Z).IsEqualTo(.5);
        await Assert.That(followed.GetFace(Upper).NurbsForm.ControlPoints[1].Z).IsEqualTo(.5);
        await Assert.That(followed.GetControlSeams().Single().Edge).IsEqualTo(seam.Edge);
        await Assert.That(followed.GetRadialEdgeUses(seam.Edge).SequenceEqual(whole.GetRadialEdgeUses(seam.Edge))).IsTrue();
        // The displaced V=1 control contributes .5 × 3/8 at the shared midpoint.
        foreach (var point in new[] { followed.GetFace(Lower).NurbsForm.Evaluate(1, .5),
                     followed.GetFace(Upper).NurbsForm.Evaluate(0, .5) })
            await Assert.That(point.Z).IsEqualTo(9d / 32).Within(1e-12);
        await Assert.That(followed.CheckTopology().Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_keep_the_cropped_neighbor_and_its_trims_when_the_field_holds_the_common_side()
    {
        var source = Panels(trim: true);
        var original = source.GetFaceControlSurface(Lower);
        var neighbor = source.GetFace(Upper);
        var loop = neighbor.Loops[0];
        var held = source.CreateFaceOffsetField(Lower, [new(new(1, 1), new(0, 0, .5))],
            SurfaceOffsetLocks.All(SurfaceOffsetLock.G0));
        var result = source.WithFaceOffsetField(Lower, held);
        var altered = result.GetFaceControlSurface(Lower);
        await Assert.That(original.GetMovedSides(altered)).IsEqualTo(SurfaceBoundarySides.None);
        await Assert.That(altered.Evaluate(.5, .5).Z - original.Evaluate(.5, .5).Z).IsEqualTo(9d / 128).Within(1e-12);
        await Assert.That(result.GetFace(Upper)).IsSameReferenceAs(neighbor);
        await Assert.That(result.GetLoop(loop)).IsSameReferenceAs(source.GetLoop(loop));
        for (var i = 0; i < source.Edges.Length; i++)
            await Assert.That(result.Edges[i].Curve).IsSameReferenceAs(source.Edges[i].Curve);
        await Assert.That(result.CheckTopology().Length).IsEqualTo(0);

        var record = BrepConverter.ToRecordWithRadialUses(source);
        var replayed = BrepConverter.ToKernel(BrepOperations.ApplyFaceOffsetField(record, Lower, held));
        await Assert.That(replayed.ReadFaceControlNet(Upper, 16).EditRefusal == FaceControlNetEditRefusal.Trimmed).IsTrue();
        await Assert.That(replayed.GetFaceControlSurface(Lower).ControlPoints.SequenceEqual(altered.ControlPoints)).IsTrue();
        await Assert.That(replayed.CheckTopology().Length).IsEqualTo(0);
    }

    private static Brep Panels(bool trim)
    {
        // Shared curved row Y=3. Z depends on V, so neither support lies in
        // a plane. Cropping the distant side leaves the shared row intact.
        var low = BrepPrimitives.CreateSurfaceSheet(Panel(0)).WithTolerance(1e-7);
        var high = trim
            ? BrepPrimitives.CreateSurfaceSheet(Panel(3), new(0, 0, .5, 1))
            : BrepPrimitives.CreateSurfaceSheet(Panel(3));
        return BrepStitcher.IntoShell([low, high.WithTolerance(1e-7)], 1e-7).Body;
    }

    private static BSplineSurface Panel(int station)
    {
        double[] knots = [0, 0, 0, 0, 1, 1, 1, 1];
        var controls = new Point3d[16];
        for (var u = 0; u < 4; u++)
            for (var v = 0; v < 4; v++)
                controls[4 * u + v] = new(v, station + u, v == 2 ? .25 : 0);
        return new(3, 3, controls, knots, knots);
    }
}
