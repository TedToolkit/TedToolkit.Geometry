// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays heal/stitch/p1.rs::the_stitch_argument_checks_are_named_causes and
// the measured boundary checks in do_simple_face_stitch_body against error/heal.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class FacePairStitchFailureTests
{
    [Test]
    public async Task Should_identify_the_three_pinned_invalid_box_face_lists()
    {
        var body = BrepPrimitives.CreateBox(default, 10, 20, 30);
        foreach (var (keep, remove) in new (BrepFaceId[], BrepFaceId[])[]
                 { ([], []), ([new(0)], []), ([new(0)], [new(1), new(2)]) })
        {
            var result = BrepStitcher.StitchFacePairs(body, keep, remove, .01);
            await Assert.That(result.BoundaryFailure is BrepFaceStitchFailure.FaceListsDiffer).IsTrue();
            await Assert.That(result.IsCompatible).IsFalse();
            await Assert.That(ReferenceEquals(result.Body, body)).IsTrue();
        }
    }

    [Test]
    public async Task Should_distinguish_topology_mismatch_and_the_greatest_nearest_vertex_distance()
    {
        var frame = Frame3d.Identity;
        var rectangle = BrepPrimitives.CreatePlanarRectangle(frame, 8, 4);
        var circle = BrepPrimitives.CreatePlanarCircle(frame, 2);
        var incompatible = BrepStitcher.StitchFacePairs([rectangle, circle], [new(new(0), new(1))], .25);
        await Assert.That(incompatible.BoundaryFailure is BrepFaceStitchFailure.FacesDoNotMatch).IsTrue();

        var smaller = BrepPrimitives.CreatePlanarRectangle(frame, 2, 2);
        var body = BrepStitcher.Gather([rectangle, smaller]);
        var apart = BrepStitcher.StitchFacePairs(body, [new(0)], [new(1)], .25);
        var failure = (BrepFaceStitchFailure.VerticesApart)apart.BoundaryFailure!;
        await Assert.That(failure.Distance).IsEqualTo(Math.Sqrt(40)).Within(1e-12);
        await Assert.That(failure.Tolerance).IsEqualTo(.25);
        await Assert.That(apart.MaximumVertexGap).IsEqualTo(0);
        await Assert.That(ReferenceEquals(apart.Body, body)).IsTrue();

        var moved = BrepPrimitives.CreatePlanarRectangle(frame.Translate(new(0, 0, .25)), 8, 4);
        var atLimit = BrepStitcher.StitchFacePairs([rectangle, moved], [new(new(0), new(1))], .25);
        await Assert.That(atLimit.BoundaryFailure).IsEqualTo(new BrepFaceStitchFailure.VerticesApart(.25, .25));
    }

    [Test]
    public async Task Should_match_the_single_vertex_of_a_point_loop_before_comparing_edge_counts()
    {
        var first = PointFace(0);
        var apart = BrepStitcher.StitchFacePairs([first, PointFace(.5)], [new(new(0), new(1))], .25);
        await Assert.That(apart.BoundaryFailure).IsEqualTo(new BrepFaceStitchFailure.VerticesApart(.5, .25));
        var coincident = BrepStitcher.StitchFacePairs([first, PointFace(0)], [new(new(0), new(1))], .25);
        await Assert.That(coincident.BoundaryFailure is BrepFaceStitchFailure.FacesDoNotMatch).IsTrue();

        static Brep PointFace(double z)
        {
            var sheet = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity.Translate(new(0, 0, z)), 8, 4);
            return new([sheet.Vertices[0]], [], [new BrepLoop([], new BrepVertexId(0))], sheet.Faces.ToArray(),
                sheet.Shells.ToArray(), sheet.Regions.ToArray());
        }
    }

    [Test]
    public async Task Should_report_the_better_endpoint_orientation_even_with_large_edge_zones()
    {
        var sheet = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 8, 4);
        var original = sheet.Edges[0];
        var start = original.Curve.Evaluate(original.Interval.Min);
        var end = original.Curve.Evaluate(original.Interval.Max);
        var lifted = new LineSegment3d(end.Along(new(0, 0, 1), .5), start.Along(new(0, 0, 1), .25));
        var body = BrepStitcher.Gather([sheet, WithEdge(sheet, lifted, 2)]);
        var result = BrepStitcher.StitchFacePairs(body, [new(new(0), new(1))], .25);
        await Assert.That(result.BoundaryFailure).IsEqualTo(new BrepFaceStitchFailure.EdgesApart(.5, .25));
        await Assert.That(ReferenceEquals(result.Body, body)).IsTrue();
    }

    [Test]
    public async Task Should_apply_the_sum_of_edge_zones_only_to_the_sampled_curve_gap()
    {
        var sheet = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 8, 4);
        var original = sheet.Edges[0];
        var start = original.Curve.Evaluate(original.Interval.Min);
        var end = original.Curve.Evaluate(original.Interval.Max);
        var middle = start.Along(end.OffsetFrom(start), .5).Along(new(0, 0, 1), 1.5);
        var bowed = new BSplineCurve(2, [start, middle, end], [0, 0, 0, 1, 1, 1]);
        var first = WithEdge(sheet, original.Curve, .125);
        var second = WithEdge(sheet, bowed, .125);
        var result = BrepStitcher.StitchFacePairs([first, second], [new(new(0), new(1))], .04);
        var failure = (BrepFaceStitchFailure.EdgesApart)result.BoundaryFailure!;
        await Assert.That(failure.Tolerance).IsEqualTo(.25);
        // z(t) = 3t(1-t). The first interior sample at 1/9 already exceeds .25.
        await Assert.That(failure.Distance).IsEqualTo(24d / 81).Within(1e-12);
        await Assert.That(result.MaximumEdgeGap).IsEqualTo(0);

        var covered = BrepStitcher.StitchFacePairs([first, WithEdge(sheet, bowed, .625)],
            [new(new(0), new(1))], .04);
        await Assert.That(covered.BoundaryFailure).IsNull();
        await Assert.That(covered.IsCompatible).IsTrue();
        // 4/9 and 5/9 are the farthest sampled points, at 60/81.
        await Assert.That(covered.MaximumEdgeGap).IsEqualTo(60d / 81).Within(1e-12);
    }

    private static Brep WithEdge(Brep sheet, ICurve3d curve, double tolerance)
    {
        var edges = sheet.Edges.ToArray();
        edges[0] = edges[0] with { Curve = curve, Tolerance = tolerance };
        return new(sheet.Vertices.ToArray(), edges, sheet.Loops.ToArray(), sheet.Faces.ToArray(),
            sheet.Shells.ToArray(), sheet.Regions.ToArray());
    }
}
