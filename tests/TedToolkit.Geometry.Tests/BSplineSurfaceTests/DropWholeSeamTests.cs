// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class DropWholeSeamTests
{
    /// <summary>Retains both full cubic traces on the same sides of a closed triangular spline.</summary>
    [Test]
    public async Task Should_keep_both_sides_of_a_subdivided_tolerant_seam_drop()
    {
        // SolidCore intersect/surface_drop_lib/p3.rs::subdivided_tolerant_seam_traces_keep_their_parameter_side.
        var surface = new BSplineSurface(1, 1,
            [new(1, 0, 0), new(-.5, 1, 0), new(-.5, -1, 0), new(1, 0, 0),
             new(1, 0, 1), new(-.5, 1, 1), new(-.5, -1, 1), new(1, 0, 1)],
            [0, 0, 1, 1], [0, 0, 1, 2, 3, 3]);
        var source = new BSplineCurve(3,
            [new(1, 0, 0), new(1, .02, 1d / 3), new(1, -.02, 2d / 3), new(1, 0, 1)], [0, 0, 0, 0, 1, 1, 1, 1]);
        var domain = new Bounds2d(0, 0, 1, 3);
        var range = new ParameterInterval(0, 1);
        const double tolerance = .01;
        // Measured by the fixed Rust whole-drop query, including its final normal-drop sweep.
        const double nativeDistance = .004803789327793184;
        const double nativeDeviation = .003202526337811062;
        const double nativeInwardQuarter = .001730769230769244;

        var drops = surface.DropCurve(source, tolerance, range, domain, keepDistant: true);

        await Assert.That(drops.Length).IsEqualTo(2);
        await Assert.That(drops.Max(drop => drop.MaximumSampledDistance)).IsEqualTo(nativeDistance).Within(1e-9);
        await Assert.That(drops.Max(drop => drop.MaximumSampledDeviation)).IsEqualTo(nativeDeviation).Within(1e-9);
        for (var i = 0; i < drops.Length; i++)
        {
            var drop = drops[i];
            var trace = drop.Trace.ParameterCurve;
            var seam = i == 0 ? domain.V.Min : domain.V.Max;
            await Assert.That(trace.Degree).IsEqualTo(3);
            await Assert.That(trace.ControlPoints.Length).IsEqualTo(13);
            await Assert.That(trace.Knots.ToArray().Distinct().SequenceEqual([0d, .25, .5, .75, 1d])).IsTrue();
            await Assert.That(drop.Trace.EvaluateUv(range.Min)).IsEqualTo(new Point2d(0, seam));
            await Assert.That(drop.Trace.EvaluateUv(range.Max)).IsEqualTo(new Point2d(1, seam));
            await Assert.That(trace.ControlPoints.ToArray().All(control => Math.Abs(control.Y - seam) < 1.5)).IsTrue();
            var firstQuarter = drop.Trace.EvaluateUv(.25);
            var lastQuarter = drop.Trace.EvaluateUv(.75);
            await Assert.That(firstQuarter.Y).IsEqualTo(i == 0 ? nativeInwardQuarter : seam).Within(1e-12);
            await Assert.That(lastQuarter.Y).IsEqualTo(i == 0 ? seam : seam - nativeInwardQuarter).Within(1e-12);
            var endpointControl = trace.ControlPoints[i == 0 ? 1 : 11];
            await Assert.That(endpointControl.Y).IsEqualTo(seam).Within(1e-12);
            await Assert.That(drop.MaximumSampledDistance).IsLessThanOrEqualTo(tolerance);
            await Assert.That(drop.MaximumSampledDeviation).IsLessThanOrEqualTo(tolerance);
        }
        // The same pinned input at .003 refuses a complete projection.
        await Assert.That(surface.DropCurve(source, .003, range, domain, keepDistant: true).Length).IsEqualTo(0);
    }
}
