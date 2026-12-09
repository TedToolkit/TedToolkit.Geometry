// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the conical seam test in solidcore/src/intersect/surface_drop_curve.rs.

namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class DropAndTrimCurveTests
{
    /// <summary>Retains both parameter sides of the closed seam and one trace for an interior ruling.</summary>
    [Test]
    [Arguments(0d, false)]
    [Arguments(0d, true)]
    [Arguments(.1, false)]
    [Arguments(.1, true)]
    public async Task Should_keep_both_conical_seam_traces_in_the_source_direction(double angle, bool reversed)
    {
        var cone = BrepPrimitives.CreateCone(Frame3d.Identity, 5, 2.5, 10);
        var surface = cone.Faces.ToArray().Single(face => face.SurfaceLabel is ConeFaceLabel).NurbsForm;
        var (sine, cosine) = Math.SinCos(angle);
        var bottom = new Point3d(5 * cosine, 5 * sine, 0);
        var top = new Point3d(2.5 * cosine, 2.5 * sine, 10);
        var source = reversed ? new LineSegment3d(top, bottom) : new LineSegment3d(bottom, top);

        var drops = surface.DropAndTrimCurve(source, 1e-6);

        if (angle == 0)
        {
            var sides = drops.Select(drop => drop.Trace.EvaluateUv(.5).X).Order();
            await Assert.That(sides.SequenceEqual(new[] { surface.DomainU.Start, surface.DomainU.End })).IsTrue();
        }
        else
        {
            await Assert.That(drops.Length).IsEqualTo(1);
            var side = drops[0].Trace.EvaluateUv(.5).X;
            await Assert.That(side).IsGreaterThan(surface.DomainU.Start).And.IsLessThan(surface.DomainU.End);
        }

        var expectedStartV = reversed ? surface.DomainV.End : surface.DomainV.Start;
        var expectedEndV = reversed ? surface.DomainV.Start : surface.DomainV.End;
        foreach (var drop in drops)
        {
            var trace = drop.Trace;
            await Assert.That((trace.DomainStart, trace.DomainEnd)).IsEqualTo((0d, 1d));
            var first = trace.EvaluateUv(0);
            var last = trace.EvaluateUv(1);
            await Assert.That(first.X).IsEqualTo(last.X).Within(1e-10);
            await Assert.That(first.Y).IsEqualTo(expectedStartV).Within(1e-9);
            await Assert.That(last.Y).IsEqualTo(expectedEndV).Within(1e-9);
            for (var i = 0; i <= 16; i++)
            {
                var station = i / 16d;
                await Assert.That(trace.Evaluate(station).OffsetFrom(source.Evaluate(station)).Length).IsLessThan(1e-9);
            }
        }
    }

    /// <summary>Distinguishes a found foot, a pruned empty solve, and an unproved empty solve on the pinned arch.</summary>
    [Test]
    public async Task Should_distinguish_bounded_singular_step_off_answers()
    {
        // solidcore/src/intersect/surface_drop_curve.rs::a_singular_start_is_skipped_only_on_a_proved_empty_drop
        var surface = new BSplineSurface(2, 1,
            [new(0, 0, 0), new(0, 1, 0), new(.5, 0, 1), new(.5, 1, 1), new(1, 0, 0), new(1, 1, 0)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        var domain = new Bounds2d(0, 0, 1, 1);
        var below = new Point3d(.5, .5, -10);
        var above = new Point3d(.5, .5, 10);
        var lower = surface.SolveSingularStepOff(below, domain, 1, null, out _);
        var upper = surface.SolveSingularStepOff(above, domain, 9.499995, null, out _);
        var recovered = surface.SolveSingularStepOff(below, domain, 11, null, out var foot);

        await Assert.That(lower).IsEqualTo(BSplineSurface.SingularStepOffResult.ProvedEmpty);
        await Assert.That(upper).IsEqualTo(BSplineSurface.SingularStepOffResult.Unproved);
        await Assert.That(recovered).IsEqualTo(BSplineSurface.SingularStepOffResult.Found);
        await Assert.That(foot.Distance).IsEqualTo(Math.Sqrt(100.25)).Within(1e-6);
    }

    /// <summary>Continues the on-surface ruling from the pole, skips a proved departure, and reports an inconclusive departure.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_require_proof_before_skipping_an_on_surface_singular_start(bool keepDistant)
    {
        const double tolerance = 5e-4;
        var surface = SurfaceOfRevolution3d.CreateCone(Frame3d.Identity, 0, 1, 1).ToBSplineSurface();
        var (sine, cosine) = Math.SinCos(.37);
        var away = new LineSegment3d(default, new(0, 0, -1));
        var radial = new LineSegment3d(default, new(cosine, sine, 0));
        var ruling = new LineSegment3d(default, new(cosine, sine, 1));

        var domain = new Bounds2d(surface.DomainU.Start, surface.DomainV.Start, surface.DomainU.End, surface.DomainV.End);
        var axisResult = surface.SolveSingularStepOff(away.Evaluate(.001), domain, tolerance, null, out _);
        await Assert.That(axisResult).IsEqualTo(BSplineSurface.SingularStepOffResult.ProvedEmpty);
        await Assert.That(Drop(away).Length).IsEqualTo(0);
        var failure = await Assert.That(() => Drop(radial)).Throws<ArithmeticException>();
        await Assert.That(failure?.Message).IsEqualTo("The singular surface curve drop found no foot point.");
        var defaultRadial = surface.DropAndTrimCurve(radial, tolerance, keepDistant: keepDistant);
        await Assert.That(defaultRadial.Length).IsEqualTo(keepDistant ? 1 : 0);

        var drops = Drop(ruling);
        await Assert.That(drops.Length).IsEqualTo(1);
        var trace = drops[0].Trace;
        await Assert.That((trace.DomainStart, trace.DomainEnd)).IsEqualTo((0d, 1d));
        await Assert.That(trace.EvaluateUv(0).Y).IsEqualTo(surface.DomainV.Start);
        await Assert.That(trace.EvaluateUv(0).X).IsEqualTo(trace.EvaluateUv(1).X).Within(1e-8);
        for (var i = 0; i <= 4; i++)
        {
            var parameter = i / 4d;
            await Assert.That(trace.Evaluate(parameter).OffsetFrom(ruling.Evaluate(parameter)).Length).IsLessThan(1e-7);
        }

        SurfaceCurveDrop[] Drop(LineSegment3d curve) => surface.DropAndTrimCurve(curve, SurfaceCurveDropBranchSelection.Closest,
            tolerance, interval: null, surfaceDomain: null, keepDistant, curveIsOnSurface: true);
    }

    /// <summary>Skips a proved pole departure even when the ordinary projection finds a distant interior foot.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_not_restart_a_pruned_pole_departure_inside_its_cut_span(bool keepDistant)
    {
        const double tolerance = 5e-4;
        var surface = SurfaceOfRevolution3d.CreateCone(Frame3d.Identity, 0, 1, 1).ToBSplineSurface();
        var (sine, cosine) = Math.SinCos(.37);
        var source = new LineSegment3d(default, new(2 * cosine, 2 * sine, -1));
        var domain = new Bounds2d(surface.DomainU.Start, surface.DomainV.Start, surface.DomainU.End, surface.DomainV.End);
        var departure = surface.SolveSingularStepOff(source.Evaluate(.001), domain, tolerance, null, out _);
        await Assert.That(departure).IsEqualTo(BSplineSurface.SingularStepOffResult.ProvedEmpty);
        await Assert.That(surface.TryDropPoint(source.Evaluate(.5), out var interior, domain)).IsTrue();
        var expectedFoot = new Point3d(.25 * cosine, .25 * sine, .25);
        await Assert.That(interior.Point.OffsetFrom(expectedFoot).Length).IsLessThan(1e-8);
        await Assert.That(interior.Distance).IsGreaterThan(tolerance);

        var drops = surface.DropAndTrimCurve(source, SurfaceCurveDropBranchSelection.Closest, tolerance,
            interval: null, surfaceDomain: domain, keepDistant, curveIsOnSurface: true);
        await Assert.That(drops.Length).IsEqualTo(0);
    }

    /// <summary>Still traces a regular on-surface segment on the incoming side of the next source cut.</summary>
    [Test]
    public async Task Should_trace_a_separate_on_surface_span_after_a_pruned_pole_departure()
    {
        var surface = SurfaceOfRevolution3d.CreateCone(Frame3d.Identity, 0, 1, 1).ToBSplineSurface();
        var (sine, cosine) = Math.SinCos(.37);
        var curve = BSplineCurve.FromControlNet(1,
            [default, new(2 * cosine, 2 * sine, -1), new(.25 * cosine, .25 * sine, .25), new(.75 * cosine, .75 * sine, .75)],
            [0, 0, 1, 1, 2, 2]);

        var drops = surface.DropAndTrimCurve(curve, SurfaceCurveDropBranchSelection.Closest, 5e-4,
            interval: null, surfaceDomain: null, keepDistant: true, curveIsOnSurface: true);
        await Assert.That(drops.Length).IsEqualTo(1);
        var trace = drops[0].Trace;
        await Assert.That((trace.DomainStart, trace.DomainEnd)).IsEqualTo((1d, 2d));
        foreach (var parameter in new[] { 1d, 1.5, 2d })
            await Assert.That(trace.Evaluate(parameter).OffsetFrom(curve.Evaluate(parameter)).Length).IsLessThan(1e-7);
    }

    /// <summary>Observes cancellation in both the explicit projection mode and its direct bounded search.</summary>
    [Test]
    public async Task Should_cancel_an_explicit_on_surface_drop()
    {
        var surface = SurfaceOfRevolution3d.CreateCone(Frame3d.Identity, 0, 1, 1).ToBSplineSurface();
        var line = new LineSegment3d(default, new(1, 0, 1));
        var canceled = new CancellationToken(canceled: true);
        await Assert.That(() => surface.DropAndTrimCurve(line, SurfaceCurveDropBranchSelection.Closest, 1e-5,
            interval: null, surfaceDomain: null, keepDistant: false, curveIsOnSurface: true, cancellationToken: canceled))
            .Throws<OperationCanceledException>();
        var domain = new Bounds2d(surface.DomainU.Start, surface.DomainV.Start, surface.DomainU.End, surface.DomainV.End);
        await Assert.That(() => surface.SolveSingularStepOff(line.Evaluate(.001), domain, 1e-5, null, out _, canceled))
            .Throws<OperationCanceledException>();
    }
}
