// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises topology/face/p3.rs::face_intersect_breps_cached's copied region boundary.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class AuthoredBoundaryCurveTests
{
    private const double Tolerance = 1e-4;

    [Test]
    [Arguments(Tolerance)]
    [Arguments(.1)]
    public async Task A_spatial_edge_outside_its_face_zone_cannot_yield_a_planar_substitute(double queryTolerance)
    {
        var source = CreateSource(false, height: .02);
        var peer = Sheet(-1, 2);
        await Assert.That(() => source.IntersectBoundary(new(0), peer, new(0), queryTolerance)).Throws<ArithmeticException>();
    }

    [Test]
    [Arguments(2)]
    [Arguments(3)]
    public async Task Zero_model_zones_preserve_exact_linear_boundaries_and_refuse_a_displaced_guide(double max)
    {
        var exact = Sheet(0, 1, tolerance: 0);
        var peer = Sheet(-1, max, tolerance: 0);
        var result = exact.IntersectBoundary(new(0), peer, new(0), Tolerance);
        await Assert.That(result.Curves.Length).IsEqualTo(4);
        var displaced = CreateSource(false).WithTolerance(0);
        await Assert.That(() => displaced.IntersectBoundary(new(0), peer, new(0), Tolerance)).Throws<ArithmeticException>();
    }

    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Coincident_planar_faces_return_the_spatial_edge_on_its_registered_clock(bool reversed, bool swap)
    {
        var source = CreateSource(reversed);
        var peer = Sheet(-1, 2);
        var first = swap ? peer : source;
        var second = swap ? source : peer;
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var edge = source.GetEdge(new(0));
        foreach (var query in new[] { first.IntersectBoundary(new(0), second, new(0), Tolerance),
                     first.IntersectBoundary(second, Tolerance), first.IntersectBoundary(new(0), second, new(0), 1e-8) })
        {
            await Assert.That(query.Curves.Length).IsEqualTo(4);
            var section = query.Curves.ToArray().Single(c => c.Interval == new ParameterInterval(2, 5));
            await Assert.That(section.IsCoincidentBoundary).IsTrue();
            foreach (var t in new[] { 2d, 2.75, 3.5, 4.25, 5 })
            {
                var expected = edge.Curve.Evaluate(reversed ? 7 - t : t);
                var actual = section.Curve.Evaluate(t);
                await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(1e-13);
                var uv = (swap ? section.FirstParameters : section.SecondParameters).Evaluate(t);
                var projected = peer.GetFace(new(0)).Surface.Evaluate(uv.X, uv.Y);
                await Assert.That(projected.OffsetFrom(new(expected.X, expected.Y, 0)).Length).IsLessThan(1e-13);
            }
        }
    }

    [Test]
    public async Task A_peer_clips_the_stored_curve_on_its_spatial_clock()
    {
        var source = CreateSource(false);
        var clip = BrepPrimitives.CreateSurfaceSheet(new BSplineSurface(1, 1,
            [new(.25, -.5, 0), new(.25, .5, 0), new(.75, -.5, 0), new(.75, .5, 0)], [0, 0, 1, 1], [0, 0, 1, 1]), tolerance: Tolerance);
        var result = source.IntersectBoundary(new(0), clip, new(0), Tolerance);
        var piece = result.Curves.ToArray().Single(c => c.Interval.Min > 2);
        await Assert.That(piece.Interval.Min).IsEqualTo(2.75).Within(1e-9);
        await Assert.That(piece.Interval.Max).IsEqualTo(4.25).Within(1e-9);
        await Assert.That(piece.Curve.Evaluate(piece.Interval.Midpoint).Z).IsEqualTo(4e-5).Within(1e-12);
    }

    [Test]
    public async Task The_authored_edge_leaves_transverse_and_distant_plane_queries_on_their_surface_sections()
    {
        var source = CreateSource(false);
        var cutting = BrepPrimitives.CreateSurfaceSheet(new BSplineSurface(1, 1,
            [new(.5, .25, -1), new(.5, .25, 1), new(.5, .75, -1), new(.5, .75, 1)], [0, 0, 1, 1], [0, 0, 1, 1]));
        var hit = source.IntersectBoundary(new(0), cutting, new(0), Tolerance);
        var line = hit.Curves.ToArray().Single();
        await Assert.That(line.IsCoincidentBoundary).IsFalse();
        await Assert.That(line.Curve.Evaluate(line.Interval.Midpoint).OffsetFrom(new(.5, .5, 0)).Length).IsLessThan(1e-12);
        var apart = source.IntersectBoundary(new(0), Sheet(-1, 2, .01), new(0), Tolerance);
        await Assert.That(apart.Curves.Length).IsEqualTo(0);
        await Assert.That(apart.Points.Length).IsEqualTo(0);
    }

    private static Brep CreateSource(bool reversed, double height = 8e-5)
    {
        var record = BrepConverter.ToRecordWithRadialUses(Sheet(0, 1));
        var spatial = new SplineCurveRecord(2, [new(0, 0, 0), new(.5, 2e-5, height), new(1, 0, 0)], [2, 2, 2, 5, 5, 5], []);
        var edge = record.Edges[0] with { Curve = spatial, Start = 2, End = 5, Tolerance = Tolerance, IsRayTraversalReversed = reversed };
        var loop = record.Loops[0];
        var slot = Array.FindIndex(loop.Trims.ToArray(), t => t.Edge == 0);
        var trim = loop.Trims[slot];
        var uv = (SplineCurve2dRecord)trim.ParameterCurve;
        loop = loop with { Trims = loop.Trims.SetItem(slot, trim with { ParameterCurve = uv with { Knots = [2, 2, 5, 5] } }) };
        record = record with { Edges = record.Edges.SetItem(0, edge), Loops = record.Loops.SetItem(0, loop) };
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(record, true);
    }

    private static Brep Sheet(double min, double max, double z = 0, double tolerance = Tolerance) =>
        BrepPrimitives.CreateSurfaceSheet(new BSplineSurface(1, 1,
            [new(min, min, z), new(min, max, z), new(max, min, z), new(max, max, z)], [0, 0, 1, 1], [0, 0, 1, 1]), tolerance: tolerance);
}
