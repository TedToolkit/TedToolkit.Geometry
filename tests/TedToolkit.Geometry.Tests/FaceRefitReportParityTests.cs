// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/surface_cvs/edit.rs::edit_faces and tests/face_cvs.rs
// (free, inner, held, followed and closed edges).

namespace TedToolkit.Geometry.Tests;

internal sealed class FaceRefitReportParityTests
{
    private static readonly BrepRefitContinuityLimits Keep = new(1e-3, Math.PI / 180, 1e-2);

    [Test]
    public async Task Should_report_installed_nets_in_request_order_and_each_edge_once_in_record_order()
    {
        var source = Panels();
        BrepFaceRefitPlan[] requests = [new(new(1), 1, 1, 1, 1), new(new(0), 2, 1, 1, 1)];
        var result = source.RefitSplineFacesWithReport(requests, 3);
        var body = result.Body ?? throw new InvalidOperationException("Missing fitted charts.");
        var report = result.Report ?? throw new InvalidOperationException("Missing edit report.");
        await Assert.That(result.Loss).IsNull();
        await Assert.That(report.Faces.Count).IsEqualTo(2);
        await Assert.That(report.Edges.Count).IsEqualTo(7);
        await Assert.That(report.Faces.Select(f => f.Face).SequenceEqual(requests.Select(p => p.Face))).IsTrue();
        await Assert.That(report.Edges.Select(e => e.Edge.Index).SequenceEqual(Enumerable.Range(0, 7))).IsTrue();
        for (var i = 0; i < requests.Length; i++)
        {
            var face = report.Faces[i];
            var before = source.GetFace(face.Face).NurbsForm;
            var after = body.GetFace(face.Face).NurbsForm;
            await Assert.That((face.Before.DegreeU, face.Before.DegreeV, face.Before.CountU, face.Before.CountV))
                .IsEqualTo((2, 1, 3, 2));
            await Assert.That((face.After.DegreeU, face.After.DegreeV, face.After.CountU, face.After.CountV))
                .IsEqualTo(i == 0 ? (1, 1, 2, 2) : (2, 1, 3, 2));
            await Assert.That(face.DeviationBound).IsEqualTo(before.GetCertifiedDeviationBound(after));
            await Assert.That(face.DeviationBound).IsEqualTo(result.DeviationBounds[i]);
        }
        // Only the upper interval [.25, 1] became a chord. The first radial
        // use of the common edge belongs to the almost unmoved lower patch.
        await Assert.That(result.DeviationBounds[0]).IsGreaterThan(.25);
        await Assert.That(result.DeviationBounds[1]).IsLessThan(1e-8);
        var join = report.Edges.Single(e => e.Kind == BrepRefitEdgeKind.Inner);
        await Assert.That(join.MaximumMovement).IsEqualTo(result.DeviationBounds.Max());
        await Assert.That(join.AngleAfterDegrees ?? -1).IsEqualTo(double.RadiansToDegrees(Math.Atan(.5) + Math.Atan(.25))).Within(1e-5);
        foreach (var item in report.Edges.Where(e => e.Edge != join.Edge))
        {
            var owner = source.GetRadialEdgeUses(item.Edge).ToArray().Single().Face;
            await Assert.That(item.Kind).IsEqualTo(BrepRefitEdgeKind.Free);
            await Assert.That(item.MaximumMovement).IsEqualTo(report.Faces.Single(row => row.Face == owner).DeviationBound);
            await Assert.That(item.AngleAfterDegrees).IsNull();
        }
    }

    [Test]
    public async Task Should_record_zero_motion_for_a_held_join_even_if_the_edited_face_moves()
    {
        var source = Panels();
        BrepFaceRefitPlan plan = new(new(1), 1, 1, 1, 1);
        var result = source.RefitSplineFacesWithReport([plan], 3);
        var after = result.Body ?? throw new InvalidOperationException("Missing chord.");
        var report = result.Report ?? throw new InvalidOperationException("Missing held-edge report.");
        var bound = report.Faces.Single().DeviationBound;
        await Assert.That(bound).IsGreaterThan(.25);
        var held = report.Edges.Single(e => e.Kind == BrepRefitEdgeKind.Held);
        await Assert.That(held.MaximumMovement).IsEqualTo(0d);
        await Assert.That(held.AngleAfterDegrees ?? -1).IsGreaterThan(40d);
        await Assert.That(after.GetEdge(held.Edge).Curve).IsSameReferenceAs(source.GetEdge(held.Edge).Curve);
        await Assert.That(report.Edges.Select(e => e.Edge.Index)
            .SequenceEqual(source.GetFaceEdgeIds(plan.Face).Select(e => e.Index).Order())).IsTrue();
        await Assert.That(report.Edges.Count(e => e.Kind == BrepRefitEdgeKind.Free &&
            e.MaximumMovement == bound && e.AngleAfterDegrees is null)).IsEqualTo(3);

        var guarded = source.RefitSplineFacesWithReport([plan], 3, Keep);
        var loss = guarded.Loss ?? throw new InvalidOperationException("Missing tangent loss.");
        await Assert.That(loss.Edge).IsEqualTo(held.Edge);
        await Assert.That(loss.AngleAfterDegrees).IsEqualTo(held.AngleAfterDegrees ?? -1).Within(1e-8);
        await Assert.That(guarded.Body).IsNull();
        await Assert.That(guarded.Report).IsNull();
        await Assert.That(guarded.DeviationBounds.SequenceEqual(result.DeviationBounds)).IsTrue();
        var miss = source.RefitSplineFacesWithReport([plan], .01, Keep);
        await Assert.That(miss.Body).IsNull();
        await Assert.That(miss.Loss).IsNull();
        await Assert.That(miss.Report).IsNull();
        await Assert.That(miss.DeviationBounds.Single()).IsEqualTo(bound);
    }

    [Test]
    public async Task Should_report_one_closed_seam_with_an_angle_even_without_the_guard()
    {
        // A quintic loop swept in Z. Its two tangent lips acquire a kink
        // when fitted as a cubic. Both trims refer to one spatial edge.
        Point3d[] ring = [new(1, 0, 0), new(1, 2, 0), new(-2, 2, 0), new(-2, -2, 0), new(1, -2, 0), new(1, 0, 0)];
        var points = new Point3d[2 * ring.Length];
        for (var i = 0; i < ring.Length; i++)
        {
            points[2 * i] = ring[i];
            points[2 * i + 1] = new(ring[i].X, ring[i].Y, 1);
        }
        var strip = new BSplineSurface(5, 1, points, [0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1], [0, 0, 1, 1]);
        var source = BrepPrimitives.CreateSplineStripSheet(strip, null).WithTolerance(1e-6);
        BrepFaceRefitPlan plan = new(new(0), 3, 1, 1, 1);
        var result = source.RefitSplineFacesWithReport([plan], 10);
        var report = result.Report ?? throw new InvalidOperationException("Missing closed seam.");
        var seam = report.Edges.Single(e => e.Kind == BrepRefitEdgeKind.Seam);
        await Assert.That(report.Edges.Count).IsEqualTo(3);
        await Assert.That(seam.AngleAfterDegrees ?? -1).IsGreaterThan(1d);
        await Assert.That(seam.MaximumMovement).IsEqualTo(report.Faces.Single().DeviationBound);
        await Assert.That(source.GetRadialEdgeUses(seam.Edge).ToArray().Select(use => use.Face.Index).SequenceEqual([0, 0])).IsTrue();
        await Assert.That(report.Edges.Count(e => e.Kind == BrepRefitEdgeKind.Free && e.AngleAfterDegrees is null)).IsEqualTo(2);
        var guarded = source.RefitSplineFacesWithReport([plan], 10, Keep);
        var loss = guarded.Loss ?? throw new InvalidOperationException("Missing lip refusal.");
        await Assert.That(loss.Edge).IsEqualTo(seam.Edge);
        await Assert.That(loss.AngleAfterDegrees).IsEqualTo(seam.AngleAfterDegrees ?? -1).Within(1e-8);
        await Assert.That(guarded.Report).IsNull();
    }

    [Test]
    public async Task Should_report_two_followed_caps_and_two_held_rails_on_the_wave_wall()
    {
        // solidcore-ops/tests/face_cvs.rs::a_wall_rebuilt_as_a_quadratic_keeps_its_caps_by_following
        var wave = new BSplineCurve(3, [default, new(1, 2, 0), new(3, 2, 0), new(4, 0, 0)], [0, 0, 0, 0, 1, 1, 1, 1]);
        var source = BrepPrimitives.CreateExtrusion([wave, new LineSegment3d(new(4, 0, 0), default)], new(0, 0, 1), 2);
        var wall = Enumerable.Range(0, source.Faces.Length)
            .Single(i => source.Faces[i].NurbsForm is { DegreeU: 1, DegreeV: 3 });
        BrepFaceRefitPlan plan = new(new(wall), 1, 2, 1, 4);
        var result = source.RefitSplineFacesWithReport([plan], .1, Keep);
        var body = result.Body ?? throw new InvalidOperationException("Missing wall.");
        var report = result.Report ?? throw new InvalidOperationException("Missing follower report.");
        var face = report.Faces.Single();
        await Assert.That(face.Face).IsEqualTo(plan.Face);
        await Assert.That(face.DeviationBound).IsGreaterThan(0d);
        await Assert.That(face.DeviationBound).IsLessThanOrEqualTo(.1);
        await Assert.That((face.After.CountU, face.After.CountV)).IsEqualTo((2, 6));
        await Assert.That(report.Edges.Count).IsEqualTo(4);
        await Assert.That(report.Edges.Count(e => e.Kind == BrepRefitEdgeKind.Followed)).IsEqualTo(2);
        foreach (var item in report.Edges)
        {
            var retained = ReferenceEquals(source.GetEdge(item.Edge).Curve, body.GetEdge(item.Edge).Curve);
            await Assert.That(item.Kind).IsEqualTo(retained ? BrepRefitEdgeKind.Held : BrepRefitEdgeKind.Followed);
            await Assert.That(item.MaximumMovement).IsEqualTo(retained ? 0 : face.DeviationBound);
            await Assert.That(item.AngleAfterDegrees.HasValue).IsTrue();
        }
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
    }

    [Test]
    public async Task Should_stop_a_canceled_selection_without_leaving_a_partial_report()
    {
        var body = Panels();
        BrepFaceRefitPlan plan = new(new(0), 2, 1, 1, 1);
        await Assert.That(() => body.RefitSplineFacesWithReport([plan], 1, Keep, new(true)))
            .Throws<OperationCanceledException>();
        var exact = body.RefitSplineFacesWithReport([plan], 1e-7, Keep);
        var report = exact.Report ?? throw new InvalidOperationException("Missing exact report.");
        await Assert.That(report.Faces.Single().DeviationBound).IsLessThan(1e-7);
        await Assert.That(report.Edges.Count(e => e.Kind == BrepRefitEdgeKind.Free && e.AngleAfterDegrees is null)).IsEqualTo(3);
    }

    // x=2u, z=2u(1-u). At the join dz/dx=1/2. On [.25,1] the chord
    // has slope -1/4, giving an opening of atan(.5)+atan(.25).
    private static Brep Panels()
    {
        var patch = new BSplineSurface(2, 1, [new(0, 0, 0), new(0, 1, 0), new(1, 0, 1), new(1, 1, 1),
            new(2, 0, 0), new(2, 1, 0)], [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        return BrepPrimitives.CreateSplineSheetGrid(patch, [.25], []);
    }
}
