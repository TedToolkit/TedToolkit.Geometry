// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-step/src/topology_tests.rs::an_edge_tolerance_covers_a_pcurve_gap_between_its_samples.

using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepSplineEdgeGapParityTests
{
    [Test]
    [Arguments(0d)]
    [Arguments(.0001)]
    [Arguments(.0005)]
    public async Task Should_cover_a_local_speed_change_between_all_import_stations(double delta)
    {
        // The first span changes speed along the bottom of the unit patch.
        // Its error 3δs(1−s)(1−2s) vanishes at both ends and the midpoint.
        // The remaining span is exact. All 17 uniform stations see zero gap.
        var face = ReadPatch(delta);
        face.ValidateTopology(requireMatchingTrimParameters: true);
        var trim = face.Loops.Single().Trims.Single(t => t.ParameterCurve is SplineCurve2dRecord { Degree: 3 });
        var index = trim.Edge!.Value;
        var edge = face.Edges[index];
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

    private static BrepRecord ReadPatch(double delta)
    {
        var source = File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_spline_shell.stp"));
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
