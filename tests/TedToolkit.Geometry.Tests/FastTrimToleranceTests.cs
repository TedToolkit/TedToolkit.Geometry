// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// topology/face/p2.rs::an_uncertified_trim_fix_keeps_the_tolerance_the_proof_keeps
// and the sampled decision in keep_trim_covered.

namespace TedToolkit.Geometry.Tests;

internal sealed class FastTrimToleranceTests
{
    private const double Zone = 1e-5;
    private static readonly BrepEdgeUseReference Corner = new(new(0), 0, 0, false);

    [Test]
    [Arguments(1e-3)]
    [Arguments(1e-6)]
    public async Task Should_close_the_box_overshoot_with_identical_edge_zones_in_both_modes(double gap)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var loop = box.GetLoop(box.GetFace(new(0)).Loops[0]);
        var first = loop.GetTrim(0);
        var id = first.Edge!.Value;
        var edge = box.GetEdge(id);
        var start = first.ParameterCurve.Evaluate(edge.Interval.Min);
        var end = first.ParameterCurve.Evaluate(edge.Interval.Max);
        var outward = start.OffsetFrom(end);
        var over = start.Along(outward, gap / outward.Length);
        var direction = end.OffsetFrom(over);
        var a = edge.Interval.Min;
        var b = edge.Interval.Max;
        var dt = b - a;
        // BSplineCurve::from_data(2, 3, 5, 1, ...) specifies dimension 2, last
        // pole 3, last knot 5 and degree 1. Keep both interior clock stations.
        var spline = new BSplineCurve(1, [over, over.Along(direction, .25), over.Along(direction, .75), end],
            [a, a, a + dt / 3, a + 2 * dt / 3, b, b]);
        var body = OpenCorner(box, spline, Zone);

        await Assert.That(body.TryFixUvTrimCurves(Corner, out var certified)).IsTrue();
        await Assert.That(body.TryFixUvTrimCurves(Corner, out var fast, certifyGeometry: false)).IsTrue();
        await Assert.That(BitConverter.DoubleToInt64Bits(fast.GetEdge(id).Tolerance))
            .IsEqualTo(BitConverter.DoubleToInt64Bits(certified.GetEdge(id).Tolerance));
        await Assert.That(fast.GetEdge(id).Tolerance).IsEqualTo(Zone);
        var fixedCurve = (BSplineCurve)fast.GetLoop(box.GetFace(new(0)).Loops[0]).GetTrim(0).ParameterCurve;
        await Assert.That(fixedCurve.ControlPoints[0]).IsEqualTo(start);
        await Assert.That(fixedCurve.ControlPoints[1]).IsEqualTo(spline.ControlPoints[1]);
        await Assert.That(fixedCurve.ControlPoints[2]).IsEqualTo(spline.ControlPoints[2]);
        await Assert.That(fixedCurve.Knots.SequenceEqual(spline.Knots)).IsTrue();
        await Assert.That(body.EvaluateParameterTrim(body.GetLoop(new(0)).GetTrim(0), 0).DistanceTo(new(start.X, start.Y)))
            .IsEqualTo(gap).Within(1e-12);
    }

    [Test]
    [Arguments(0d, .0004)]
    [Arguments(2e-6, .0004)]
    [Arguments(0d, 4e-6)]
    public async Task Should_propagate_twice_the_observed_gap_only_for_a_raise(double before, double moved)
    {
        var source = MovedVertex(before, moved);
        await Assert.That(source.TryFixUvTrimCurves(Corner, out var fast, certifyGeometry: false)).IsTrue();
        await Assert.That(fast.TrySampleEdgeTrimGap(Corner, out var gap)).IsTrue();
        await Assert.That(gap.Maximum).IsEqualTo(moved).Within(1e-12);
        var edge = fast.GetEdge(new(0));
        await Assert.That(edge.Tolerance).IsEqualTo(Math.Max(Zone, 2 * gap.Maximum));
        await Assert.That(fast.GetVertex(new(0)).Tolerance).IsEqualTo(edge.Tolerance);
        await Assert.That(fast.GetVertex(new(1)).Tolerance).IsEqualTo(edge.Tolerance);
        await Assert.That(fast.GetEdge(new(1)).Tolerance).IsEqualTo(Zone);
        await Assert.That(source.GetEdge(new(0)).Tolerance).IsEqualTo(Zone);
        await Assert.That(source.GetVertex(new(1)).Tolerance).IsEqualTo(Zone);
    }

    [Test]
    [Arguments(7.5e-6, .0004)]
    [Arguments(.0002, .0004)]
    [Arguments(0d, .006)]
    public async Task Should_use_the_proof_if_the_prior_sample_or_the_model_limit_blocks_the_raise(double before, double moved)
    {
        var source = MovedVertex(before, moved);
        await Assert.That(source.TryFixUvTrimCurves(Corner, out var fast, certifyGeometry: false)).IsTrue();
        await Assert.That(source.TryFixUvTrimCurves(Corner, out var certified)).IsTrue();
        var expected = certified.GetEdge(new(0)).Tolerance;
        await Assert.That(fast.GetEdge(new(0)).Tolerance).IsEqualTo(expected);
        if (before > Zone)
            await Assert.That(expected).IsEqualTo(Zone);
        else
        {
            await Assert.That(expected).IsGreaterThanOrEqualTo(moved - 1e-12);
            await Assert.That(expected).IsLessThan(2 * moved);
        }
    }

    [Test]
    public async Task Should_keep_the_input_on_refusal_and_cancel_before_the_first_edit()
    {
        var closed = MovedVertex(0, .0004, incomingMiss: 0);
        await Assert.That(closed.TryFixUvTrimCurves(Corner, out var unchanged, certifyGeometry: false)).IsFalse();
        await Assert.That(ReferenceEquals(closed, unchanged)).IsTrue();
        var source = MovedVertex(.051, .0004);
        await Assert.That(source.TryFixUvTrimCurves(Corner, out var result, certifyGeometry: false)).IsFalse();
        await Assert.That(ReferenceEquals(source, result)).IsTrue();
        await Assert.That(() => source.TryFixUvTrimCurves(Corner, out _, false, new CancellationToken(true)))
            .Throws<OperationCanceledException>();
    }

    // The incoming trim ends one micron short, so the joint is open even if the
    // outgoing trim initially agrees exactly with its edge. A vertex move alone
    // does not create the UV gap required by fix_uv_trim_curves.
    private static Brep MovedVertex(double before, double moved, double incomingMiss = 1e-6) =>
        OpenCorner(BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1),
            new LineSegment3d(new(before, 0, 0), new(1, 0, 0)), Zone, moved, incomingMiss);

    private static Brep OpenCorner(Brep source, ICurve3d replacement, double zone, double? moved = null, double incomingMiss = 0)
    {
        var loops = source.Loops.ToArray();
        var loopId = source.GetFace(new(0)).Loops[0];
        var loop = loops[loopId.Index];
        var trims = Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
        trims[0] = trims[0] with { ParameterCurve = replacement };
        if (incomingMiss > 0)
            trims[^1] = trims[^1] with { ParameterCurve = new LineSegment3d(new(0, 1, 0), new(0, incomingMiss, 0)) };
        loops[loopId.Index] = new(trims);
        var edges = source.Edges.ToArray();
        var vertices = source.Vertices.ToArray();
        for (var i = 0; i < edges.Length; i++)
            edges[i] = edges[i] with { Tolerance = zone };
        for (var i = 0; i < vertices.Length; i++)
            vertices[i] = vertices[i] with { Tolerance = zone };
        if (moved.HasValue)
            vertices[0] = vertices[0] with { Point = new(moved.Value, 0, 0) };
        return new(vertices, edges, loops, source.Faces.ToArray(), source.Shells.ToArray(), source.Regions.ToArray());
    }
}
