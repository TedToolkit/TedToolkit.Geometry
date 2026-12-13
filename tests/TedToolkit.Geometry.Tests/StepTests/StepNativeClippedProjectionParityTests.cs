// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes SolidCore intersect/surface_drop_lib/p1.rs::drop_and_trim_curve_in_context at the repository pin.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepNativeClippedProjectionParityTests
{
    [Test]
    [Arguments(0.0031545047662860596)]
    [Arguments(0.006309009532572119)]
    public async Task Should_retain_the_four_native_clipped_projections_of_the_authored_seam(double zone)
    {
        const double split = 3.5649722247514824e-7;
        const double earlierEnd = 8.99546575254837;
        const double lowerU = -3.1415610508163283;
        const double upperU = 3.141624256363258;
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "step_tangent_coil_wire_scale0_998.stp");
        var imported = StepGeometryReader.ReadSolids(StepPart21.Parse(File.ReadAllText(path)));
        await Assert.That(imported.Failures).IsEmpty();
        var body = imported.Bodies.Single();
        var faceIndex = body.FaceOrigins.IndexOf(343UL);
        var face = body.Record.Faces[faceIndex];
        var loop = body.Record.Loops[face.Loops.Single()];
        var edgeIndex = loop.Trims.Where(trim => trim.Edge.HasValue).GroupBy(trim => trim.Edge!.Value)
            .Single(uses => uses.Count() == 2).Key;
        var kernel = BrepConverter.ToKernel(body.Record);
        var carrier = kernel.GetFace(new(faceIndex)).NurbsForm;
        var edge = kernel.GetEdge(new(edgeIndex));
        var u = carrier.DomainU;
        var v = carrier.DomainV;
        await Assert.That(u.Start).IsEqualTo(lowerU).Within(1e-10);
        await Assert.That(u.End).IsEqualTo(upperU).Within(1e-10);
        await Assert.That(v.Start).IsEqualTo(0.0);
        await Assert.That(v.End).IsEqualTo(12.566370614359172).Within(1e-12);

        var chart = new Bounds2d(u.Start, v.Start, u.End, v.End);
        var pieces = carrier.DropAndTrimCurve(edge.Curve, SurfaceCurveDropBranchSelection.AllClosest, zone,
            edge.Interval, chart, keepDistant: false, curveIsOnSurface: true);
        await Assert.That(pieces.Length).IsEqualTo(4);
        await Assert.That(pieces.Select(p => p.Trace.ParameterCurve.Degree).SequenceEqual([1, 1, 3, 3])).IsTrue();
        await Assert.That(pieces.Select(p => p.Trace.ParameterCurve.ControlPoints.Length).SequenceEqual([2, 2, 193, 97])).IsTrue();

        var clocks = new[] { (0.0, split), (0.0, split), (split, edge.Interval.Max), (split, earlierEnd) };
        var startU = new[] { lowerU, 3.1415626954071674, upperU, upperU };
        Point2d[] endUv = [new(lowerU, 3.564340625618939e-7), new(3.1415626954071674, 3.564340618648624e-7),
            new(3.141607258747484, 8.995414614430564), new(Math.PI, 8.995414260011678)];
        for (var i = 0; i < pieces.Length; i++)
        {
            var trace = pieces[i].Trace;
            await Assert.That(trace.DomainStart).IsEqualTo(clocks[i].Item1).Within(1e-11);
            await Assert.That(trace.DomainEnd).IsEqualTo(clocks[i].Item2).Within(1e-11);
            var start = trace.EvaluateUv(trace.DomainStart, SplineKnotSide.Right);
            var end = trace.EvaluateUv(trace.DomainEnd, SplineKnotSide.Left);
            await Assert.That(start.X).IsEqualTo(startU[i]).Within(1e-10);
            await Assert.That(start.Y).IsEqualTo(0.0).Within(1e-12);
            await Assert.That(end.X).IsEqualTo(endUv[i].X).Within(1e-9);
            await Assert.That(end.Y).IsEqualTo(endUv[i].Y).Within(1e-9);
        }
        await Assert.That(pieces.Max(p => p.MaximumSampledDistance)).IsEqualTo(0.002557114422132455).Within(1e-9);
        await Assert.That(pieces.Max(p => p.MaximumSampledDeviation)).IsEqualTo(2.7814698468788034e-5).Within(1e-9);
    }
}
