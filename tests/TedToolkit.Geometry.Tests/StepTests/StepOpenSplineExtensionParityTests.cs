// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-step/src/assembly_tests.rs (flat end spans), assembly.rs::patch_to_edges
// and topology_tests.rs::a_pcurve_a_little_past_a_spline_patchs_knot_range_is_put_on_it.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepOpenSplineExtensionParityTests
{
    private const string Continued = "spline patches continued past their knot range to their faces' trims";

    [Test]
    [Arguments(-.099, 1.099, true)]
    [Arguments(-.099, 1.099, false)]
    [Arguments(-.1, 1d, true)]
    [Arguments(0d, 1.08, true)]
    public async Task Should_continue_one_patch_to_both_edge_limits_and_report_it_once(double low, double high, bool authored)
    {
        var result = StepGeometryReader.ReadSolids(Sheet(low, high, authored));
        await Assert.That(result.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", result.Failures.Select(f => f.Message)));
        var body = result.Bodies.Single();
        await Assert.That(body.Notes.Single(n => n.Contains(Continued, StringComparison.Ordinal))).IsEqualTo($"1 {Continued}");
        var record = body.Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That((record.Faces.Length, record.Edges.Length, record.Vertices.Length)).IsEqualTo((2, 7, 6));
        var patch = (BSplineSurface)SurfaceConverter.ToKernel(record.Faces[0].Surface!);
        var tolerance = authored ? 1e-12 : body.ToleranceMillimeters;
        await Assert.That(patch.DomainU.Start).IsEqualTo(low).Within(tolerance);
        await Assert.That(patch.DomainU.End).IsEqualTo(high).Within(tolerance);
        await Assert.That((patch.DomainV.Start, patch.DomainV.End)).IsEqualTo((0d, 1d));
        // The larger support keeps its original parameterisation, including the reversed top and left uses.
        foreach (var u in new[] { low, 0, .375, 1, high })
            await Assert.That(patch.Evaluate(u, .5).OffsetFrom(new(u, .5, 0)).Length).IsLessThan(tolerance);

        var loop = record.Loops[record.Faces[0].Loops[0]];
        await Assert.That(loop.Trims.Count(trim => trim.IsReversed)).IsEqualTo(2);
        foreach (var use in loop.Trims)
        {
            var edge = record.Edges[use.Edge!.Value];
            var uv = UvCurveConverter.ToKernel((UvCurveRecord)use.ParameterCurve);
            var curve = CurveConverter.ToKernel(edge.Curve);
            foreach (var t in new[] { 2d, 3.5, 5 })
            {
                var p = uv.Evaluate(t);
                await Assert.That(patch.Evaluate(p.X, p.Y).OffsetFrom(curve.Evaluate(t)).Length).IsLessThan(body.ToleranceMillimeters);
            }
        }
    }

    [Test]
    [Arguments(-.102, 1d)]
    [Arguments(-.102, 1.099)]
    [Arguments(0d, 1.102)]
    public async Task Should_refuse_an_overrun_measured_on_the_original_span_even_after_extending_the_opposite_end(
        double low, double high)
    {
        var exchange = Sheet(low, high, authored: true);
        var reader = new StepGeometryReader(exchange, 27);
        await Assert.That(() => reader.ReadSplineFace(85)).Throws<StepGeometryException>();
        var result = StepGeometryReader.ReadSolids(exchange);
        await Assert.That(result.Bodies.IsEmpty).IsTrue();
        await Assert.That(result.Failures.Single().EntityId).IsEqualTo(88UL);
    }

    [Test]
    [Arguments(0d)]
    [Arguments(-.00001)]
    public async Task Should_omit_the_note_for_trims_inside_or_seated_on_the_original_range(double low)
    {
        var result = StepGeometryReader.ReadSolids(Sheet(low, 1, authored: true));
        await Assert.That(result.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", result.Failures.Select(f => f.Message)));
        var body = result.Bodies.Single();
        await Assert.That(body.Notes.Any(n => n.Contains(Continued, StringComparison.Ordinal))).IsFalse();
        var patch = (BSplineSurface)SurfaceConverter.ToKernel(body.Record.Faces[0].Surface!);
        await Assert.That((patch.DomainU.Start, patch.DomainU.End)).IsEqualTo((0d, 1d));
    }

    [Test]
    public async Task Should_retain_a_real_transverse_overrun_even_when_it_is_less_than_the_edge_reach()
    {
        // The two corners on the left already force continuation in U. Their V
        // offsets are below the file tolerance but far above floating-point noise.
        var result = StepGeometryReader.ReadSolids(Sheet(-.099, 1, authored: false, overrun: .00001));
        await Assert.That(result.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", result.Failures.Select(f => f.Message)));
        var record = result.Bodies.Single().Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var patch = (BSplineSurface)SurfaceConverter.ToKernel(record.Faces[0].Surface!);
        await Assert.That(patch.DomainU.Start).IsEqualTo(-.099).Within(1e-12);
        await Assert.That(patch.DomainV.Start).IsEqualTo(-.00001).Within(1e-12);
        await Assert.That(patch.DomainV.End).IsEqualTo(1.00001).Within(1e-12);
    }

    private static StepExchange Sheet(double low, double high, bool authored, double overrun = 0)
    {
        // Hold #20 on the unit square while moving its spatial boundary and matching U trims.
        // The neighboring rational face still shares #51 and has both ends on its own support.
        var source = File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_spline_shell.stp"))
            .Replace("((#1,#4),(#2,#3))", "((#901,#904),(#902,#903))", StringComparison.Ordinal)
            .Replace("#88=SHELL_BASED_SURFACE_MODEL('',(#87));", """
                #88=SHELL_BASED_SURFACE_MODEL('',(#87));
                #900=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#88),#27);
                #901=CARTESIAN_POINT('',(0.,0.,0.));
                #902=CARTESIAN_POINT('',(1.,0.,0.));
                #903=CARTESIAN_POINT('',(1.,1.,0.));
                #904=CARTESIAN_POINT('',(0.,1.,0.));
                """, StringComparison.Ordinal);
        foreach (var id in new[] { 1, 4, 100, 140, 160, 161 })
            Move(id, "0.", low);
        foreach (var id in new[] { 2, 3, 101, 128, 129, 141 })
            Move(id, "1.", high);
        if (overrun > 0)
        {
            var x = StepPart21Writer.FormatReal(low);
            source = source.Replace($"#1=CARTESIAN_POINT('',({x},0.,0.));",
                $"#1=CARTESIAN_POINT('',({x},{StepPart21Writer.FormatReal(-overrun)},0.));", StringComparison.Ordinal);
            source = source.Replace($"#4=CARTESIAN_POINT('',({x},1.,0.));",
                $"#4=CARTESIAN_POINT('',({x},{StepPart21Writer.FormatReal(1 + overrun)},0.));", StringComparison.Ordinal);
        }
        if (!authored)
        {
            // Keep the neighbor's guide #124. Face #85 must recover all four uses from space.
            source = source.Replace("(#124,#132)", "(#124)", StringComparison.Ordinal);
            foreach (var edge in new[] { 0, 2, 3 })
                source = source.Replace($"#4{edge},.T.);", $"#3{edge},.T.);", StringComparison.Ordinal);
        }
        return StepPart21.Parse(source);

        void Move(int id, string original, double target)
        {
            source = source.Replace($"#{id}=CARTESIAN_POINT('',({original},",
                $"#{id}=CARTESIAN_POINT('',({StepPart21Writer.FormatReal(target)},", StringComparison.Ordinal);
        }
    }
}
