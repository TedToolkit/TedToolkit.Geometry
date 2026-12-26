// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Native 6f07890 STEP roundtrip integration witness.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class SphericalBoundaryMoveRoundTripTests
{
    [Test]
    public async Task Should_import_shelled_revolved_ring_with_spherical_cut_trims_within_edge_tolerances()
    {
        Point3d[] points = [new(5, 0, 0), new(25, 0, 0), new(25, 0, -5), new(5, 0, -5)];
        var profile = Enumerable.Range(0, points.Length).Select(i =>
            new LineSegment3d(points[i], points[(i + 1) % points.Length]).ToBSplineCurve()).ToArray();
        var ring = Exchange(BrepPrimitives.CreateRotationalSweep(profile, default, new(0, 0, 1), 270, capEnds: true));
        var sphere = Exchange(BrepPrimitives.CreateSphere(Frame3d.Identity.Translate(new(-2.5, 5, -2.5)), 10));
        var cut = Exchange(Brep.Boolean(ring, sphere, BrepBooleanOperation.Difference));
        var open = cut.FindFaceAt(new(0, -15, -2.5), 1e-2);
        await Assert.That(open.HasValue).IsTrue();
        var shelled = cut.Shell(-1, [open!.Value]);

        var data = new StepPart21Writer();
        var items = new StepGeometryWriter(data).AddBrep(BrepConverter.ToRecord(shelled), "shelled");
        await Assert.That(items.Solids.Length).IsEqualTo(1);
        var step = data.WriteFile("shelled.stp", "AUTOMOTIVE_DESIGN");
        var imported = StepGeometryReader.ReadSolids(StepPart21.Parse(step));
        await Assert.That(imported.Failures.Length).IsEqualTo(0);
        await Assert.That(imported.Bodies.Length).IsEqualTo(1);
        var back = BrepConverter.ToKernel(imported.Bodies[0].Record, validateTopology: true);

        for (var fi = 0; fi < back.Faces.Length; fi++)
        {
            var face = back.GetFace(new(fi));
            // Native SurfaceEval uses the authored carrier, wraps closed axes and
            // continues the endpoint spans of open axes for point/first-partial
            // evaluation. A lifted UV outside the modeled rectangle is meaningful.
            var surface = (ISurface3d?)face.Plane ?? new PeriodicSplineSurface3d(face.NurbsForm).WithBoundaryContinuation();
            foreach (var loop in face.Loops.ToArray())
            for (var ti = 0; ti < back.GetLoop(loop).TrimCount; ti++)
            {
                var trim = back.GetLoopTrim(new(new(fi), false), loop, ti);
                if (trim.Edge is not { } edgeId)
                    continue;
                var edge = back.GetEdge(edgeId);
                var worst = 0d;
                var worstFraction = 0d;
                var continuedSamples = 0;
                var outsideModeled = 0;
                for (var i = 0; i <= 2000; i++)
                {
                    var fraction = i / 2000d;
                    // The native regression compares the authored spatial edge and
                    // UV trim at the same intrinsic parameter, independently of
                    // the direction of the loop use and the trim's own interval.
                    var t = edge.Interval.Min + edge.Interval.Length * fraction;
                    var p = edge.Curve.Evaluate(t);
                    var uv = EvaluateAuthoredTrim(trim.ParameterCurve, t);
                    if (face.Plane is null && !face.Surface.ActiveSurfaceBounds.Contains(uv))
                    {
                        if (outsideModeled++ == 0)
                            Console.WriteLine($"Edge {edgeId.Index}, face {fi}, fraction {fraction:R}: UV {uv} outside modeled {face.Surface.ActiveSurfaceBounds}.");
                    }
                    if (face.Plane is null && !face.NurbsForm.ActiveSurfaceBounds.Contains(uv))
                    {
                        if (continuedSamples++ == 0)
                            Console.WriteLine($"Edge {edgeId.Index}, face {fi}, fraction {fraction:R}: UV {uv} outside {face.NurbsForm.ActiveSurfaceBounds}.");
                    }
                    var q = surface.EvaluateWithDerivatives(uv.X, uv.Y).Point;
                    var distance = p.OffsetFrom(q).Length;
                    if (!double.IsFinite(distance))
                        throw new ArithmeticException("The sampled STEP trim gap is nonfinite.");
                    if (distance > worst)
                    {
                        worst = distance;
                        worstFraction = fraction;
                    }
                }
                Console.WriteLine($"Edge {edgeId.Index}, face {fi}: gap {worst:R} at {worstFraction:R}, tolerance {edge.Tolerance:R}, sites outside modeled {outsideModeled}, continued {continuedSamples}.");
                await Assert.That(worst).IsLessThanOrEqualTo(edge.Tolerance)
                    .Because($"edge {edgeId.Index} on face {fi}, worst gap at fraction {worstFraction:R}");
            }
        }

        static Brep Exchange(Brep body) => BrepConverter.ToKernel(BrepConverter.ToRecord(body), validateTopology: true);

        static Point2d EvaluateAuthoredTrim(ICurve3d curve, double parameter)
        {
            while (curve is BoundedUvCurve bounded)
                curve = bounded.Source;
            if (curve is ICurve2d planar)
            {
                if (!planar.TryEvaluate(parameter, out var uv))
                    throw new ArithmeticException("The authored trim is undefined at an intrinsic edge parameter.");
                return uv;
            }
            var point = curve.Evaluate(parameter);
            return new(point.X, point.Y);
        }
    }
}
