// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts planar edge coverage in solidcore-step/src/assembly.rs::raise_edges for a recovered planar projection.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepPlanarSplineLiftParityTests
{
    [Test]
    [Arguments(0d)]
    [Arguments(.0001)]
    [Arguments(.0005)]
    public async Task Should_cover_the_hidden_peak_on_a_generated_plane_trim(double delta)
    {
        var face = ReadPlane(delta, .0001);
        face.ValidateTopology(requireMatchingTrimParameters: true);
        var edge = face.Edges.Single(e => e.Curve is SplineCurveRecord { Degree: 3 });
        var index = face.Edges.IndexOf(edge);
        var trim = face.Loops.Single().Trims.Single(t => t.Edge == index);
        var guide = UvCurveConverter.ToKernel((UvCurveRecord)trim.ParameterCurve);
        var spatial = CurveConverter.ToKernel(edge.Curve);
        const double stated = 1e-4;
        var peak = delta / (2 * Math.Sqrt(3));
        var expected = Math.Max(stated, 2 * peak);
        await Assert.That((edge.Start, edge.End)).IsEqualTo((0d, 1d));
        await Assert.That(edge.Tolerance).IsGreaterThanOrEqualTo(expected - 1e-12);
        await Assert.That(edge.Tolerance).IsLessThanOrEqualTo(expected + .02 * stated);
        await Assert.That(face.Vertices[edge.StartVertex!.Value].Tolerance).IsEqualTo(edge.Tolerance);
        await Assert.That(face.Vertices[edge.EndVertex!.Value].Tolerance).IsEqualTo(edge.Tolerance);
        await Assert.That(face.Edges.Where(e => e != edge).All(e => e.Tolerance == stated)).IsTrue();

        // The 17 fallback sites and both span midpoints miss the entire excursion.
        for (var i = 0; i <= 16; i++)
            await Assert.That(Height(i / 16d)).IsLessThan(1e-12);
        await Assert.That(Height(1d / 256)).IsLessThan(1e-12);
        await Assert.That(Height(129d / 256)).IsLessThan(1e-12);
        foreach (var sign in new[] { -1d, 1d })
        {
            var t = (1 + sign / Math.Sqrt(3)) / 256;
            var uv = guide.Evaluate(t);
            await Assert.That(uv.X).IsEqualTo(t).Within(1e-12);
            await Assert.That(uv.Y).IsEqualTo(0d).Within(1e-12);
            await Assert.That(Height(t)).IsEqualTo(peak).Within(1e-12);
        }

        double Height(double t) => Math.Abs(spatial.Evaluate(t).Z);
    }

    [Test]
    public async Task Should_return_a_proof_above_the_plane_growth_cap_to_the_fallback_stations()
    {
        // The peak needs .000288... mm. The proof may cover only .0001 mm.
        var face = ReadPlane(.0005, 1e-7);
        await Assert.That(face.Edges.All(e => e.Tolerance == 1e-7)).IsTrue();
    }

    private static BrepRecord ReadPlane(double delta, double tolerance)
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "step_spline_shell.stp");
        // Use the first unit square with a named plane and one free spatial edge.
        // The cubic Z in its first 1/128 is 3δs(1-s)(1-2s). Its UV projection is (t,0).
        var source = File.ReadAllText(path)
            .Replace("#20=B_SPLINE_SURFACE_WITH_KNOTS('',1,1,((#1,#4),(#2,#3)),.UNSPECIFIED.,.F.,.F.,.F.,(2,2),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.);", """
                #900=DIRECTION('',(0.,0.,1.));
                #901=DIRECTION('',(1.,0.,0.));
                #902=AXIS2_PLACEMENT_3D('',#1,#900,#901);
                #20=PLANE('',#902);
                """, StringComparison.Ordinal)
            .Replace("#50=EDGE_CURVE('',#11,#12,#40,.T.);", "#50=EDGE_CURVE('',#11,#12,#30,.T.);", StringComparison.Ordinal)
            .Replace("LENGTH_MEASURE(0.0001)", $"LENGTH_MEASURE({StepPart21Writer.FormatReal(tolerance)})", StringComparison.Ordinal)
            .Replace("#30=B_SPLINE_CURVE_WITH_KNOTS('',1,(#1,#2),.UNSPECIFIED.,.F.,.F.,(2,2),(2.,5.),.UNSPECIFIED.);",
                $"""
                #903=CARTESIAN_POINT('',({StepPart21Writer.FormatReal(1d / 384)},0.,{StepPart21Writer.FormatReal(delta)}));
                #904=CARTESIAN_POINT('',({StepPart21Writer.FormatReal(2d / 384)},0.,{StepPart21Writer.FormatReal(-delta)}));
                #905=CARTESIAN_POINT('',(0.0078125,0.,0.));
                #906=CARTESIAN_POINT('',({StepPart21Writer.FormatReal(130d / 384)},0.,0.));
                #907=CARTESIAN_POINT('',({StepPart21Writer.FormatReal(257d / 384)},0.,0.));
                #30=B_SPLINE_CURVE_WITH_KNOTS('',3,(#1,#903,#904,#905,#906,#907,#2),.UNSPECIFIED.,.F.,.F.,(4,3,4),(0.,0.0078125,1.),.UNSPECIFIED.);
                """, StringComparison.Ordinal);
        return new StepGeometryReader(StepPart21.Parse(source), 27).ReadPlanarFace(85);
    }
}
