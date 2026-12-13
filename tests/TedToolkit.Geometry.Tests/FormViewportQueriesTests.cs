// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the embedded cases in solidcore/src/eval/forms_view_queries.rs.

using System.Numerics;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FormViewportQueriesTests
{
    private static readonly FormViewportProjection Ortho = new(Transform3d.Identity, new(10, 20), new(800, 600));
    private static readonly FormViewportProjection Perspective = Ortho with
    {
        WorldToClip = Transform3d.FromRowVectorMatrix([1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0]),
    };

    [Test]
    public async Task Should_report_the_curve_source_fraction_and_refuse_an_outside_pointer()
    {
        var hits = FormViewportQueries.CurveHits(Ortho, new(315, 320), 9, Curve);
        await Assert.That(hits[0].Fraction).IsEqualTo(.2625).Within(1e-6);
        await Assert.That(hits[0].Point.OffsetFrom(new(-.2375, 0, 0)).Length).IsLessThan(1e-6);
        await Assert.That(FormViewportQueries.CurveHits(Ortho, new(315, 340), 9, Curve).Count).IsEqualTo(0);
        var portable = FormViewportOperations.CurveHits(Ortho, new(315, 320), 9, fraction => new Coordinate3(fraction - .5, 0, 0)).First();
        await Assert.That(portable.Fraction).IsEqualTo(hits[0].Fraction);
        await Assert.That(portable.Point).IsEqualTo(new Coordinate3(hits[0].Point.X, 0, 0));

        static Point3d? Curve(double t) => new Point3d(t - .5, 0, 0);
    }

    [Test]
    public async Task Should_use_clip_weights_to_find_the_original_segment_witness()
    {
        var start = new Point3d(-1, 0, 2);
        var end = new Point3d(5, 0, 10);
        var pointer = new Vector2(410, 320);
        var hit = FormViewportQueries.SegmentHit(Perspective, pointer, start, end) ??
                  throw new InvalidOperationException("The original perspective segment must project.");
        await Assert.That(hit.DistanceSquared).IsEqualTo(0f);
        await Assert.That(hit.Fraction).IsEqualTo(1d / 6).Within(1e-12);
        await Assert.That(Perspective.TryProject(hit.Point, out var projected)).IsTrue();
        await Assert.That(projected).IsEqualTo(pointer);
        var reverse = FormViewportQueries.SegmentHit(Perspective, pointer, end, start) ??
                      throw new InvalidOperationException("The reversed original segment must project.");
        await Assert.That(reverse.Point.OffsetFrom(hit.Point).Length).IsLessThan(1e-12);
        var ortho = FormViewportQueries.SegmentHit(Ortho, new(1210, 320), start, end);
        await Assert.That(ortho).IsEqualTo(new FormViewportCurveHit(0, .5, new(2, 0, 6)));
        var portable = FormViewportOperations.SegmentHit(Perspective, pointer, new(-1, 0, 2), new(5, 0, 10));
        await Assert.That(portable).IsEqualTo((0f, new Coordinate3(hit.Point.X, hit.Point.Y, hit.Point.Z)));
        await Assert.That(FormViewportQueries.SegmentHit(Perspective, pointer, start with { Z = -2 }, end)).IsNull();
    }

    [Test]
    public async Task Should_refuse_truncated_bounds_and_keep_eye_plane_crossings()
    {
        var left = new Bounds3d(-.8, -.2, 0, -.4, .2, 0);
        var right = new Bounds3d(.4, -.2, 0, .8, .2, 0);
        var boxes = Enumerable.Repeat(right, 9).Concat([left, left]).ToArray();
        var index = FormViewportBoundsIndex.Create(boxes) ?? throw new InvalidOperationException("The original bounds must index.");
        await Assert.That(index.TryGetCandidates(Ortho, new(170, 320), 9, 1, out var truncated)).IsFalse();
        await Assert.That(truncated).IsNull();
        await Assert.That(index.TryGetCandidates(Ortho, new(170, 320), 9, 2, out var leftMatches)).IsTrue();
        await Assert.That(leftMatches is not null && leftMatches.SequenceEqual([9, 10])).IsTrue();
        await Assert.That(index.TryGetCandidates(Ortho, new(410, 320), 9, 1, out var none)).IsTrue();
        await Assert.That(none?.Count).IsEqualTo(0);

        var crossing = FormViewportOperations.CreateBoundsIndex([(new Coordinate3(8, 8, -1), new Coordinate3(9, 9, 1))]) ??
                       throw new InvalidOperationException("The eye-plane crossing has finite world bounds.");
        await Assert.That(crossing.TryGetCandidates(Perspective, new(410, 320), 0, 1, out var candidates)).IsTrue();
        await Assert.That(candidates is not null && candidates.SequenceEqual([0])).IsTrue();
        await Assert.That(FormViewportOperations.CreateBoundsIndex([(new Coordinate3(2, 0, 0), default)])).IsNull();
        await Assert.That(FormViewportOperations.CreateBoundsIndex(Enumerable.Repeat((default(Coordinate3), default(Coordinate3)),
            FormViewportOperations.MaximumCurves + 1))).IsNull();
    }

    [Test]
    public async Task Should_preserve_the_source_total_order_of_signed_zero_box_centers()
    {
        var boxes = new Bounds3d[9];
        for (var i = 0; i < boxes.Length; i++)
            boxes[i] = new Bounds3d(new Point3d(i % 2 == 0 ? 0d : -0d, 0, 0));
        var index = FormViewportBoundsIndex.Create(boxes) ?? throw new InvalidOperationException("Both signed zeros form finite bounds.");
        await Assert.That(index.TryGetCandidates(Ortho, new(410, 320), 0, 9, out var matches)).IsTrue();
        await Assert.That(matches is not null && matches.SequenceEqual([1, 3, 5, 7, 0, 2, 4, 6, 8])).IsTrue();
    }

    [Test]
    public async Task Should_distinguish_touching_support_from_earlier_context_hits()
    {
        var point = new Point3d(1, 0, 10);
        var view = FormViewportQueries.Visibility(point, default, new(0, 0, 1), new(.01, 0, 0), .05, true) ??
                   throw new InvalidOperationException("A valid perspective sightline has a context ray through the model point.");
        await Assert.That(view.ContextOrigin.Along(view.ContextDirection, view.ContextDepth).OffsetFrom(point).Length).IsLessThan(1e-12);
        await Assert.That(FormViewportQueries.Occludes(view.ContextOrigin, view.ContextDepth, view.ContextDepth)).IsFalse();
        await Assert.That(FormViewportQueries.Occludes(view.ContextOrigin, view.ContextDepth, view.ContextDepth - 1e-6)).IsTrue();
        await Assert.That(view.OwnSurfaceVisible(9.95)).IsTrue();
        await Assert.That(view.OwnSurfaceVisible(9.8)).IsFalse();

        var ortho = FormViewportOperations.PrepareVisibility(new(1, 0, 10), default, new(0, 0, 1), new(.01, 0, 0), .05, false) ??
                    throw new InvalidOperationException("An orthographic sightline retains its direction.");
        await Assert.That(ortho.ContextRay).IsEqualTo((new Coordinate3(1, 0, 0), new Coordinate3(0, 0, 1), 10d));
        await Assert.That(ortho.OwnSurfaceVisible(null)).IsTrue();
        await Assert.That(FormViewportOperations.Occludes(default, 10, Math.BitDecrement(10))).IsFalse();
        await Assert.That(FormViewportOperations.DistanceSquared(new(1, 0, 10), default)).IsEqualTo(101d);
    }

    [Test]
    [Arguments(1e-10, false)]
    [Arguments(1e-9, false)]
    [Arguments(1.1e-9, true)]
    [Arguments(1e200, false)]
    public async Task Should_require_a_finite_perspective_ray_above_the_original_length_floor(double distance, bool success)
    {
        var perspective = FormViewportOperations.PrepareVisibility(new(0, 0, distance), default, new(0, 0, 1), default, .05, true);
        await Assert.That(perspective is not null).IsEqualTo(success);
        var ortho = FormViewportOperations.PrepareVisibility(new(0, 0, distance), default, new(0, 0, 1), default, .05, false);
        await Assert.That(ortho?.ContextRay.Depth).IsEqualTo(distance);
    }

    [Test]
    public async Task Should_hit_both_sides_of_a_shared_triangle_edge_and_keep_the_first_nearest_hit()
    {
        var ray = FormViewportOperations.CreateRay(default, new(0, 0, -2)) ??
                  throw new InvalidOperationException("A ray with a negative dominant axis must be supported.");
        Coordinate3 a = new(-1, -1, -4), b = new(1, -1, -4), c = new(1, 1, -4), d = new(-1, 1, -4);
        await Assert.That(ray.Hit(a, b, c)).IsEqualTo(2d);
        await Assert.That(ray.Hit(c, d, a)).IsEqualTo(2d);
        await Assert.That(ray.Hit(a, a, c)).IsNull();
        await Assert.That(ray.Hit(a with { Z = 4 }, b with { Z = 4 }, c with { Z = 4 })).IsNull();
        await Assert.That(ray.Nearest([null, (a, b, c), (c, d, a)])).IsEqualTo((2d, 1));
        await Assert.That(FormViewportOperations.CreateRay(default, default)).IsNull();
        await Assert.That(FormViewportOperations.CreateRay(default, new(double.NaN, 1, 0))).IsNull();
    }

    [Test]
    public async Task Should_measure_finite_pointer_segments_and_oriented_ring_angles()
    {
        await Assert.That(FormViewportOperations.PixelDistance(default, new(3, 4))).IsEqualTo(5f);
        await Assert.That(FormViewportOperations.PixelComponent(new(3, 4), new(-1, 1))).IsEqualTo(1f);
        await Assert.That(FormViewportOperations.PixelSegmentDistance(new(5, 4), default, new(2, 0))).IsEqualTo(5f);
        await Assert.That(FormViewportOperations.PixelSegmentDistance(new(3, 4), default, default)).IsEqualTo(5f);
        await Assert.That(FormViewportOperations.RingAngle(new(0, -2, 1), new(1, 0, 0), new(0, 1, 0))).IsEqualTo(-Math.PI / 2);
    }
}
