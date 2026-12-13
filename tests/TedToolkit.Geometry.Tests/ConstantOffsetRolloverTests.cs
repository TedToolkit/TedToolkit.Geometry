// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the constant-offset angular bound at a classified side crossing.

namespace TedToolkit.Geometry.Tests;

internal sealed class ConstantOffsetRolloverTests
{
    [Test]
    [Arguments(1d, -.01, 1e-5, .001, false)]
    [Arguments(.01, -1d, 1e-5, .001, false)]
    [Arguments(.01, -.01, 1e-5, .001, true)]
    [Arguments(.01, -.01, 1e-5, 1e-4, false)]
    [Arguments(1d, -1d, 2e-4, .001, true)]
    [Arguments(1e12, 1e12, 1e-5, .001, false)]
    [Arguments(0d, 0d, 1e-5, .001, true)]
    [Arguments(0d, 0d, 0d, .001, false)]
    public async Task Should_classify_the_shallow_turn_using_both_offset_lengths_and_the_body_zone(
        double firstOffset, double secondOffset, double bodyTolerance, double solverAngle, bool tangent)
    {
        var (source, blend, a, b, edge) = Setup();
        var body = source.WithTolerance(bodyTolerance);
        await Assert.That(body.TryGetBlendRolloverStep(blend, a, b, true, default, out var raw, .001)).IsTrue();
        await Assert.That(raw.First.IsTangent).IsTrue();
        await Assert.That(raw.First.Edge).IsEqualTo(edge);
        await Assert.That(body.TryGetBlendRolloverStep(blend, a, b, (firstOffset, secondOffset),
            true, default, out var step, solverAngle)).IsTrue();
        await Assert.That(step.First.IsTangent).IsEqualTo(tangent);
        await Assert.That(step.First.TrimSideFaces).IsEqualTo(!tangent);
        if (tangent)
            await Assert.That(step.First.Edge).IsEqualTo(edge);
        else
            await Assert.That(step.First.Edge).IsNull();
    }

    [Test]
    public async Task Should_reject_nonfinite_solver_offsets_and_honor_cancellation()
    {
        var (body, blend, a, b, _) = Setup();
        await Assert.That(() => body.TryGetBlendRolloverStep(blend, a, b, (double.NaN, 0),
            true, default, out _)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => body.TryGetBlendRolloverStep(blend, a, b, (1, double.PositiveInfinity),
            true, default, out _)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => body.TryGetBlendRolloverStep(blend, a, b, (1, 1),
            true, default, out _, cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    private static (Brep Body, BSplineSurface Blend, BlendRolloverSideSearch First,
        BlendRolloverSideSearch Second, BrepEdgeId Edge) Setup()
    {
        Point3d[] corners = [new(0, 0, 0), new(1, 0, 0), new(2, -.0002, 0), new(2, 2, 0), new(0, 2, 0)];
        var profile = corners.Select((p, i) => new LineSegment3d(p, corners[(i + 1) % corners.Length]).ToBSplineCurve()).ToArray();
        var body = BrepPrimitives.CreateLinearSweep(profile, new(0, 0, 1), 1);
        var face = body.FindFace(new(.5, 0, .5))!.Value;
        var edge = body.ClosestEdgeTo(new(1, 0, .5))!.Value.Edge!.Value;
        var leaving = new BlendRolloverRail(face, new LineSegment3d(new(.2, 0, .5), new(1.8, 0, .5)));
        var retained = new BlendRolloverRail(face, new LineSegment3d(new(.2, 0, .8), new(.8, 0, .8)));
        if (!body.TryAnalyzeBlendRollover(leaving, retained, false, out var classification))
            throw new InvalidOperationException("The front rail must cross the shallow crease.");
        var blend = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)).CreatePatch(new(0, 0, 1, 1));
        var chart = new LineSegment3d(default, new(1, 0, 0)).ToBSplineCurve();
        return (body, blend, new(leaving, classification.First, chart), new(retained, classification.Second, chart), edge);
    }
}
