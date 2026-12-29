// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/curve_gap.rs::GapFace::same_parameter_gap and
// solidcore-step/src/topology_tests.rs::an_edge_tolerance_covers_a_pcurve_gap_between_its_samples.

using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepLineSplineLiftParityTests
{
    [Test]
    [Arguments(0d)]
    [Arguments(.0001)]
    [Arguments(.0005)]
    public async Task Should_cover_a_line_lift_between_stations_on_its_normalized_edge_clock(double delta)
    {
        // The first span changes speed along the bottom of the unit patch.
        // Its error 3δs(1−s)(1−2s) vanishes at both ends and the midpoint.
        // The remaining span is exact. All 17 uniform stations see zero gap.
        var face = ReadPatch(delta);
        face.ValidateTopology(requireMatchingTrimParameters: true);
        var trim = face.Loops.Single().Trims.Single(t => t.ParameterCurve is SplineCurve2dRecord { Degree: 3 });
        var index = trim.Edge!.Value;
        var edge = face.Edges[index];
        await Assert.That(edge.Curve is SegmentRecord).IsTrue();
        await Assert.That(edge.Start).IsEqualTo(0d);
        await Assert.That(edge.End).IsEqualTo(1d);
        const double stated = 1e-4;
        var peak = delta / (2 * Math.Sqrt(3));
        var expected = Math.Max(stated, 2 * peak);
        await Assert.That(edge.Tolerance).IsGreaterThanOrEqualTo(expected - 1e-12);
        await Assert.That(edge.Tolerance).IsLessThanOrEqualTo(expected + .02 * stated);
        await Assert.That(face.Vertices[edge.StartVertex!.Value].Tolerance).IsEqualTo(edge.Tolerance);
        await Assert.That(face.Vertices[edge.EndVertex!.Value].Tolerance).IsEqualTo(edge.Tolerance);
        await Assert.That(face.Edges.Where((_, i) => i != index).All(e => Math.Abs(e.Tolerance - stated) < 1e-12)).IsTrue();
        var points = ((SplineCurve2dRecord)trim.ParameterCurve).Controls;
        await Assert.That(points[1].X).IsEqualTo(1d / 384 + delta).Within(1e-13);
    }

    [Test]
    public async Task Should_cover_only_the_active_line_interval_and_return_large_gaps_to_sampling()
    {
        var patch = new BSplineSurface(1, 1, [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var segment = new LineSegment3d(default, new(1, 0, 0));
        var edge = new SurfaceBoundaryEdge(segment, new(.25, .75));
        var guide = new BSplineCurve2d(1, [new(.25, 0), new(.5, .0002), new(.75, 0)], [.25, .25, .5, .75, .75]);
        var held = StepGeometryReader.TryProveSplineEdgeTolerance(edge, guide, patch, 1e-5, .001,
            out var reach, out var fit);
        await Assert.That(held).IsTrue();
        await Assert.That(reach).IsEqualTo(0d);
        await Assert.That(fit).IsGreaterThanOrEqualTo(.0004 - 1e-12);
        await Assert.That(fit).IsLessThan(.001);
        var capped = StepGeometryReader.TryProveSplineEdgeTolerance(edge, guide, patch, 1e-7, 1e-7, out _, out _);
        await Assert.That(capped).IsFalse();
    }

    private static BrepRecord ReadPatch(double delta)
    {
        var source = File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_spline_shell.stp"));
        // The STEP direction has speed 2 and starts at x = -.5. Its native
        // parameters .25.. .75 become the modeled segment's 0..1. The
        // producer's 7..11 must be carried onto that same clock.
        source = source.Replace(
            "#30=B_SPLINE_CURVE_WITH_KNOTS('',1,(#1,#2),.UNSPECIFIED.,.F.,.F.,(2,2),(2.,5.),.UNSPECIFIED.);",
            """
            #910=CARTESIAN_POINT('',(-0.5,0.,0.));
            #911=DIRECTION('',(1.,0.,0.));
            #912=VECTOR('',#911,2.);
            #30=LINE('',#910,#912);
            """, StringComparison.Ordinal);
        var input = source.Replace(
            "#102=B_SPLINE_CURVE_WITH_KNOTS('',1,(#100,#101),.UNSPECIFIED.,.F.,.F.,(2,2),(7.,11.),.UNSPECIFIED.);",
            $"""
            #900=CARTESIAN_POINT('',({StepPart21Writer.FormatReal(1d / 384 + delta)},0.));
            #901=CARTESIAN_POINT('',({StepPart21Writer.FormatReal(2d / 384 - delta)},0.));
            #902=CARTESIAN_POINT('',(0.0078125,0.));
            #903=CARTESIAN_POINT('',({StepPart21Writer.FormatReal(130d / 384)},0.));
            #904=CARTESIAN_POINT('',({StepPart21Writer.FormatReal(257d / 384)},0.));
            #102=B_SPLINE_CURVE_WITH_KNOTS('',3,(#100,#900,#901,#902,#903,#904,#101),.UNSPECIFIED.,.F.,.F.,(4,3,4),(7.,7.03125,11.),.UNSPECIFIED.);
            """, StringComparison.Ordinal);
        return new StepGeometryReader(StepPart21.Parse(input), 27).ReadSplineFace(85);
    }
}
