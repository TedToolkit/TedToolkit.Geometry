// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-step/tests/knot_line_slab.rs. See NOTICE.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepSplineKnotLimitParityTests
{
    [Test]
    public async Task Should_import_the_split_roof_with_the_edge_knot_just_past_the_carrier_knot_line()
    {
        // #63 reaches y = 5.00000088 at its interior knot. The two uses on
        // #29 must cover the adjacent roof patches without a collapsed trim.
        var exchange = StepPart21.Parse(ReadSlab());
        var result = StepGeometryReader.ReadSolids(exchange);
        await Assert.That(result.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var imported = result.Bodies.Single();
        await Assert.That(imported.SourceEntityId).IsEqualTo(196UL);
        var record = imported.Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var slab = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(slab.IsManifoldSolid).IsTrue();
        var report = slab.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(report.IsValid).IsTrue().Because(string.Join(" | ", report.Findings));

        var context = StepRepresentationContext.Read(exchange, imported.RepresentationContextId!.Value);
        var fileTolerance = context.DistanceUncertaintyMillimeters!.Value;
        await Assert.That(fileTolerance).IsEqualTo(1e-7).Within(1e-14);
        var divider = record.Edges.Single(e => e.Curve is SplineCurveRecord { Degree: 1, Controls.Length: 3 });
        var id = new BrepEdgeId(record.Edges.IndexOf(divider));
        var edge = slab.GetEdge(id);
        var uses = slab.GetRadialEdgeUses(id).ToArray();
        await Assert.That(uses.Length).IsEqualTo(2);
        await Assert.That(edge.Tolerance).IsLessThanOrEqualTo(1000 * fileTolerance);
        foreach (var use in uses)
        {
            var face = slab.GetFace(use.Face);
            var trim = slab.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            var guide = (BSplineCurve2d)trim.ParameterCurve;
            var gap = LargestLiftGap(edge, guide, face.NurbsForm);
            // The brief excursion near t=1 falls between the reader's uniform stations.
            await Assert.That(gap).IsGreaterThan(fileTolerance);
            await Assert.That(gap).IsLessThanOrEqualTo(edge.Tolerance);
        }

        // 10 x 15 x 2 base plus the integral of 3u(1-u) over the footprint.
        const double volume = 375;
        await Assert.That(slab.GetVolume(1e-6)).IsEqualTo(volume).Within(1e-6 * volume);
    }

    private static double LargestLiftGap(BrepEdge edge, BSplineCurve2d guide, BSplineSurface support)
    {
        // Subdivide the union of the two clocks, even when only the UV fit has
        // inserted a knot. Winding changes traversal but never the edge clock.
        var cuts = new SortedSet<double> { edge.Interval.Min, edge.Interval.Max };
        foreach (var knot in ((BSplineCurve)edge.Curve).Knots)
            if (edge.Interval.Min < knot && knot < edge.Interval.Max)
                cuts.Add(knot);
        foreach (var knot in guide.Knots)
            if (edge.Interval.Min < knot && knot < edge.Interval.Max)
                cuts.Add(knot);

        var worst = 0d;
        var start = edge.Interval.Min;
        foreach (var end in cuts)
        {
            if (!(start < end))
                continue;
            for (var i = 0; i <= 256; i++)
            {
                var side = i == 256 ? SplineKnotSide.Left : SplineKnotSide.Right;
                var time = double.Lerp(start, end, i / 256d);
                var uv = guide.Evaluate(time, side);
                var lifted = support.Evaluate(uv.X, uv.Y);
                worst = Math.Max(worst, lifted.OffsetFrom(edge.Curve.Evaluate(time, side)).Length);
            }
            start = end;
        }
        return worst;
    }

    private static string ReadSlab()
    {
        // Read only the Part 21 string embedded in the pinned STEP integration test.
        var source = File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "knot_line_slab.rs"));
        const string begin = "ISO-10303-21;";
        const string end = "END-ISO-10303-21;";
        var first = source.IndexOf(begin, StringComparison.Ordinal);
        if (first < 0)
            throw new InvalidDataException("The pinned knot-line slab fixture has no STEP header.");
        var last = source.IndexOf(end, first, StringComparison.Ordinal);
        if (last < 0)
            throw new InvalidDataException("The pinned knot-line slab fixture has no STEP terminator.");
        return source[first..(last + end.Length)];
    }
}
