// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/surface_cvs/field.rs::{field_of_moves,field_face}
// and surface_cvs.rs::{spline_face,follow_and_splice,splice_judged,untrimmed_face}.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class OffsetFollowerRoleParityTests
{
    private static readonly BrepFaceId Lower = new(0);
    private static readonly BrepFaceId Upper = new(1);

    [Test]
    public async Task Should_follow_an_authored_plane_but_refuse_the_same_trim_on_an_affine_spline()
    {
        var spline = Panels();
        var follower = spline.Faces[Upper.Index];
        var support = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var plane = FaceRecord.FromPlane(SurfaceConverter.WritePlane(support),
            new(0, 0, 3, 2), follower.Loops, follower.FirstSideIsReversed, follower.MassAttribute)
            with { Tolerance = follower.Tolerance };
        var planar = spline with { Faces = spline.Faces.SetItem(Upper.Index, plane) };
        var original = JsonSerializer.Serialize(spline);
        var source = BrepConverter.ToKernel(spline);
        var reference = BrepConverter.ToKernel(planar);
        await Assert.That(source.GetFace(Upper).Plane).IsNull();
        await Assert.That(source.GetFace(Upper).NurbsForm.DomainV.End).IsEqualTo(2d);
        await Assert.That(source.ReadFaceControlNet(Upper, 16).EditRefusal == FaceControlNetEditRefusal.Trimmed).IsTrue();
        await Assert.That(source.GetControlSeams().Length).IsEqualTo(0);
        await Assert.That(reference.GetFace(Upper).Plane).IsNotNull();

        var seam = source.GetFaceEdgeIds(Lower).ToArray()
            .Single(id => source.GetRadialEdgeUses(id).Length == 2);
        var uses = source.GetRadialEdgeUses(seam).ToArray();
        var field = BrepOperations.CreateFaceOffsetField(spline, Lower, [new(new(1, 3), new(0, .5, 0))]);
        // Both supports map (u,v) to (u,v,0). Only the explicit plane can
        // acquire a new trim when there is no editable row across the seam.
        var output = BrepOperations.ApplyFaceOffsetField(planar, Lower, field);
        var body = BrepConverter.ToKernel(output);
        await Assert.That(output.Faces[Upper.Index].Plane).IsEqualTo(plane.Plane);
        await Assert.That(body.GetRadialEdgeUses(seam).SequenceEqual(uses)).IsTrue();
        await Assert.That(body.CheckTopology().Length).IsEqualTo(0);
        var edge = body.GetEdge(seam);
        var middle = edge.Curve.Evaluate((edge.Interval.Min + edge.Interval.Max) / 2);
        await Assert.That(middle.X).IsEqualTo(1.5).Within(1e-12);
        await Assert.That(middle.Y).IsEqualTo(3d / 16).Within(1e-12);
        await Assert.That(middle.Z).IsEqualTo(0d).Within(1e-12);

        await Assert.That(() => source.WithFaceOffsetField(Lower, field)).Throws<NotSupportedException>();
        await Assert.That(() => BrepOperations.ApplyFaceOffsetField(spline, Lower, field)).Throws<NotSupportedException>();
        await Assert.That(JsonSerializer.Serialize(spline)).IsEqualTo(original);
    }

    private static BrepRecord Panels()
    {
        // The lower wall has an interior seam control. The upper chart ends
        // at V=2, while its authored trim stops at V=1 on the opposite side.
        double[] knots = [0, 0, 0, 0, 1, 1, 1, 1];
        var points = new Point3d[16];
        for (var u = 0; u < 4; u++)
            for (var v = 0; v < 4; v++)
                points[4 * u + v] = new(u, v - 3, 0);
        var lower = BrepPrimitives.CreateSurfaceSheet(new BSplineSurface(3, 3, points, knots, knots));
        var upper = BrepPrimitives.CreateSurfaceSheet(new BSplineSurface(1, 1,
            [default, new(0, 2, 0), new(3, 0, 0), new(3, 2, 0)], [0, 0, 3, 3], [0, 0, 2, 2]), new(0, 0, 3, 1));
        var shell = BrepStitcher.IntoShell([lower.WithTolerance(1e-7), upper.WithTolerance(1e-7)], 1e-7).Body;
        return BrepConverter.ToRecordWithRadialUses(shell);
    }
}
