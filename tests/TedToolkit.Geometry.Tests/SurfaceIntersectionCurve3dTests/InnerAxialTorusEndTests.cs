// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests;

internal sealed class InnerAxialTorusEndTests
{
    private const double FitTolerance = 2.5e-9;

    /// <summary>Verifies the distinct end cuts on the two held tube charts of the pinned boss-root round.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_fit_a_transverse_end_without_crossing_its_sweep_cell(bool atStart)
    {
        var farAngle = Math.Asin(.75);
        var sharedAngle = Math.Atan2(11.508112245203474, 16.357363863159545);
        var entryAngle = atStart ? -farAngle : sharedAngle;
        var sweep = atStart ? sharedAngle + farAngle : farAngle - sharedAngle;
        var y = atStart ? -15d : 15d;
        var torus = CreateProfile(entryAngle);
        var plane = new PlanarSurface3d(new(0, y, 0), new(1, 0, 0), new(0, 0, 1));
        var domain = new Bounds2d(0, 0, sweep, Math.PI / 2);
        var result = SurfaceIntersections.FitInnerAxialTorusEnd(torus, domain, plane, new(-30, 0, 30, 20), atStart, FitTolerance);
        await Assert.That(result).IsNotNull();
        await Assert.That(result!.Curves.Length).IsEqualTo(1);
        var piece = result.Curves[0];
        var chart = result.Torus.ModeledDomain;
        var xyz = piece.Curve;
        var uv = piece.TorusParameters;
        var planar = piece.PlaneParameters;
        await Assert.That(piece.PlaneLiftDeviationBound).IsLessThanOrEqualTo(FitTolerance);
        await Assert.That(piece.TorusLiftDeviationBound).IsLessThanOrEqualTo(FitTolerance);
        await Assert.That(piece.IsTangent).IsFalse();
        await Assert.That(uv.ControlPoints[0].Y).IsEqualTo(chart.V.Min);
        await Assert.That(uv.ControlPoints[^1].Y).IsEqualTo(chart.V.Max);
        await Assert.That(xyz.ControlPoints[0].OffsetFrom(new(Math.Sqrt(175), y, 12)).Length).IsLessThan(FitTolerance);
        await Assert.That(xyz.ControlPoints[^1].OffsetFrom(new(Math.Sqrt(259), y, 10)).Length).IsLessThan(FitTolerance);
        await Assert.That((uv.DomainStart, uv.DomainEnd)).IsEqualTo((xyz.DomainStart, xyz.DomainEnd));
        await Assert.That((planar.DomainStart, planar.DomainEnd)).IsEqualTo((xyz.DomainStart, xyz.DomainEnd));
        var controls = uv.ControlPoints.ToArray();
        await Assert.That(controls.Zip(controls.Skip(1)).All(pair => pair.First.Y <= pair.Second.Y)).IsTrue();
    }

    /// <summary>Verifies that a tangent terminal remains outside the transverse-root fitter.</summary>
    [Test]
    public async Task Should_leave_a_tangent_end_to_the_existing_tangent_fitter()
    {
        var torus = CreateProfile(0);
        var plane = new PlanarSurface3d(new(20, 0, 0), new(0, 1, 0), new(0, 0, 1));
        var result = SurfaceIntersections.FitInnerAxialTorusEnd(torus, new(0, 0, 1, Math.PI / 2), plane,
            new(-30, 0, 30, 20), atStart: true, FitTolerance);
        await Assert.That(result).IsNull();
    }

    private static TorusFaceLabel CreateProfile(double start)
    {
        var (sin, cos) = Math.SinCos(start);
        if (!Frame3d.TryCreateFromStep(new(0, 0, 12), new(0, 0, 1), new(cos, sin, 0), out var frame))
            throw new InvalidOperationException("The archive-derived torus frame could not be represented.");
        return new(frame, 22, 2, Math.PI);
    }
}
