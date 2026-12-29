// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-step/src/topology_tests.rs::spline_circles_a_rounding_past_a_quarter_line_end_on_it
// and assembly.rs::raise_edges on the same authored rational supports.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepStoredConicLiftParityTests
{
    [Test]
    [Arguments("cylinder_nurbs.step", 78, 2)]
    [Arguments("dome_nurbs.step", 71, 1)]
    public async Task Should_keep_the_quarter_clock_and_the_file_allowance_on_circular_forms_and_seams(
        string fixture, int supportFace, int rimCount)
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", fixture);
        var result = StepGeometryReader.ReadSolids(StepPart21.Parse(File.ReadAllText(path)));
        await Assert.That(result.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", result.Failures.Select(f => f.Message)));
        var body = result.Bodies.Single();
        var record = body.Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        const double stated = 1e-7;
        await Assert.That(body.ToleranceMillimeters).IsEqualTo(stated);
        // A spline dome adds an exact weighted isocurve at its pole. It is
        // the second quarter-circle form even without an analytic label.
        var forms = record.Edges.Where(edge => edge.Curve is HomogeneousSplineCurveRecord { Degree: 2 } or
            SplineCurveRecord { Degree: 2, Weights.IsEmpty: false }).ToArray();
        await Assert.That(forms.Count(e => e.CurveLabel is CircleRecord)).IsEqualTo(rimCount);
        await Assert.That(forms.Length).IsEqualTo(2);
        foreach (var form in forms)
        {
            if (form.CurveLabel is CircleRecord)
            {
                await Assert.That(form.Curve is HomogeneousSplineCurveRecord).IsTrue();
                await Assert.That(form.End - form.Start).IsEqualTo(4d);
            }
            else
            {
                var meridian = (BSplineCurve)CurveConverter.ToKernel(form.Curve);
                await Assert.That(StepGeometryReader.TryReadSplineCircle(meridian, out var circle)).IsTrue();
                await Assert.That(circle.Radius).IsEqualTo(20d).Within(1e-12);
                await Assert.That((form.Start, form.End)).IsEqualTo((0d, 1d));
                var middle = 20 * Math.Sqrt(.5);
                await Assert.That(meridian.Evaluate(.5).OffsetFrom(new(middle, 0, middle)).Length).IsLessThan(1e-12);
            }
            await Assert.That(form.Start).IsEqualTo(Math.Truncate(form.Start));
            await Assert.That(form.End).IsEqualTo(Math.Truncate(form.End));
        }
        foreach (var edge in record.Edges)
            await Assert.That(edge.Tolerance).IsEqualTo(stated);

        // The full rims meet the weighted patch on the stored quarter chart.
        // The dome adds a pole meridian and the cylinder adds a straight seam.
        // Their two boundary uses run over the same spatial interval.
        var kernel = BrepConverter.ToKernel(record, validateTopology: true);
        var index = body.FaceOrigins.IndexOf((ulong)supportFace);
        var patch = kernel.GetFace(new(index)).NurbsForm;
        var loop = record.Loops[record.Faces[index].Loops.Single()];
        var uses = loop.Trims.Where(trim => trim.Edge.HasValue).ToArray();
        await Assert.That(uses.Length).IsEqualTo(rimCount + 2);
        await Assert.That(uses.GroupBy(trim => trim.Edge).Single(g => g.Count() == 2).Count(trim => trim.IsReversed)).IsEqualTo(1);
        foreach (var use in uses)
        {
            var edge = use.Edge!.Value;
            var witness = StepWindingLiftParityTests.Inspect(kernel.GetEdge(new(edge)), patch, stated, use);
            await Assert.That(witness.Accepted).IsEqualTo(1);
            await Assert.That(witness.Target).IsEqualTo(stated);
        }
    }
}
