// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-ops/tests/face_cvs.rs::a_rebuild_that_breaks_a_tangent_seam_is_refused_under_keep.

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceRebuildFollowerParityTests
{
    private static readonly BrepRefitContinuityLimits Keep = new(1e-3, Math.PI / 180, 1e-2);
    private static readonly double[] Quadratic = [0, 0, 0, 1, 1, 1];

    [Test]
    public async Task Should_name_the_held_edge_and_opening_angles_when_the_tangent_panels_lose_G1()
    {
        var source = TangentPanels();
        var edge = source.GetControlSeams().Single().Edge;
        var plan = new BrepFaceRefitPlan(Lower(source), 1, 3, 1, 1);
        var proposed = source.RefitSplineFaces([plan], 2.5, default);
        var accepted = proposed.Body ?? throw new InvalidOperationException();
        await Assert.That(accepted.GetEdge(edge).Curve).IsSameReferenceAs(source.GetEdge(edge).Curve);
        await Assert.That(accepted.CheckTopology().Length).IsEqualTo(0);

        var guarded = source.RefitSplineFacesWithContinuity([plan], 2.5, Keep);
        await Assert.That(guarded.Body).IsNull();
        await Assert.That(guarded.DeviationBounds.SequenceEqual(proposed.DeviationBounds)).IsTrue();
        var loss = guarded.Loss ?? throw new InvalidOperationException();
        await Assert.That(loss.Edge).IsEqualTo(edge);
        await Assert.That(loss.Before).IsEqualTo(1);
        await Assert.That(loss.After).IsEqualTo((int?)0);
        await Assert.That(loss.AngleBeforeDegrees).IsLessThan(1d);
        await Assert.That(loss.AngleAfterDegrees).IsGreaterThan(1d);
        await Assert.That(loss.AngleAfterDegrees).IsEqualTo(MaximumDegrees(accepted, edge)).Within(1e-9);
        await Assert.That(source.GetFace(plan.Face).NurbsForm.DegreeU).IsEqualTo(2);
    }

    [Test]
    public async Task Should_hold_only_the_order_originally_met_under_the_same_limits()
    {
        // A pair of restrictions of z=(y-1)^2. Replacing the first with its chord
        // loses curvature continuity even if the 45 degree angle is allowed.
        var source = BrepStitcher.IntoShell([Panel(0), Panel(1)], 1e-6).Body;
        var plan = new BrepFaceRefitPlan(Lower(source), 1, 1, 1, 1);
        var fitted = source.RefitSplineFacesWithContinuity([plan], 2.5, Keep with { NormalAngleRadians = 1 });
        var loss = fitted.Loss ?? throw new InvalidOperationException();
        await Assert.That(fitted.Body).IsNull();
        await Assert.That(loss.Before).IsEqualTo(2);
        await Assert.That(loss.After).IsEqualTo((int?)1);
        await Assert.That(loss.AngleAfterDegrees).IsEqualTo(45d).Within(1e-6);
        var loose = source.RefitSplineFacesWithContinuity([plan], 2.5, new(1e-3, 1, 3));
        await Assert.That(loose.Body).IsNotNull();
        await Assert.That(loose.Loss).IsNull();

        static Brep Panel(int start)
        {
            var points = new Point3d[6];
            for (var i = 0; i < 3; i++)
                for (var j = 0; j < 2; j++)
                    points[2 * i + j] = new(j, start + i * .5, i == 2 * start ? 1 : 0);
            var patch = new BSplineSurface(2, 1, points, Quadratic, [0, 0, 1, 1]);
            return BrepPrimitives.CreateRectangularSplineSheet(patch, null).WithTolerance(1e-6);
        }
    }

    [Test]
    public async Task Should_keep_the_tangent_seam_for_an_exact_fit_and_report_a_deviation_miss_before_continuity()
    {
        var source = TangentPanels();
        var plan = new BrepFaceRefitPlan(Lower(source), 2, 3, 1, 1);
        var exact = source.RefitSplineFacesWithContinuity([plan], 1e-6, Keep);
        await Assert.That(exact.Body).IsNotNull();
        await Assert.That(exact.Loss).IsNull();
        var miss = source.RefitSplineFacesWithContinuity([plan with { DegreeU = 1 }], .01, Keep);
        await Assert.That(miss.Body).IsNull();
        await Assert.That(miss.Loss).IsNull();
        await Assert.That(miss.DeviationBounds[0]).IsGreaterThan(.01);
    }

    [Test]
    public async Task Should_project_onto_opposite_halves_of_a_closed_panel_to_detect_a_new_kink()
    {
        // Two matching end tangents. A single cubic follows the loop but
        // its two interior controls are displaced from the common tangent.
        Point3d[] ring = [new(1, 0, 0), new(1, 2, 0), new(-2, 2, 0), new(-2, -2, 0), new(1, -2, 0), new(1, 0, 0)];
        var points = new Point3d[2 * ring.Length];
        for (var i = 0; i < ring.Length; i++)
        {
            points[2 * i] = ring[i];
            points[2 * i + 1] = new(ring[i].X, ring[i].Y, 1);
        }
        var strip = new BSplineSurface(5, 1, points, [0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1], [0, 0, 1, 1]);
        var source = BrepPrimitives.CreateSplineStripSheet(strip, null).WithTolerance(1e-6);
        BrepFaceRefitPlan plan = new(new(0), 3, 1, 1, 1);
        var result = source.RefitSplineFacesWithContinuity([plan], 10, Keep);
        var loss = result.Loss ?? throw new InvalidOperationException();
        await Assert.That(result.Body).IsNull();
        await Assert.That(source.GetRadialEdgeUses(loss.Edge).Length).IsEqualTo(2);
        await Assert.That(loss.Before).IsEqualTo(2);
        await Assert.That(loss.After).IsEqualTo((int?)0);
        await Assert.That(loss.AngleAfterDegrees).IsGreaterThan(1d);
    }

    [Test]
    public async Task Should_reject_invalid_limits_duplicate_faces_and_cancel_before_fitting()
    {
        var source = TangentPanels();
        BrepFaceRefitPlan plan = new(Lower(source), 1, 3, 1, 1);
        foreach (var limits in new[] { Keep with { Gap = -1 }, Keep with { NormalAngleRadians = double.NaN },
            Keep with { CurvatureJump = double.PositiveInfinity } })
            await Assert.That(() => source.RefitSplineFacesWithContinuity([plan], 2.5, limits))
                .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => source.RefitSplineFacesWithContinuity([plan, plan], 2.5, Keep))
            .Throws<ArgumentException>();
        await Assert.That(() => source.RefitSplineFacesWithContinuity([plan], 2.5, Keep, new(true)))
            .Throws<OperationCanceledException>();
    }

    private static double MaximumDegrees(Brep source, BrepEdgeId edge)
    {
        var pair = source.GetOutwardSeamFaceUses(edge) ?? throw new InvalidOperationException();
        var stations = source.SampleEdgeContinuity(edge, pair.First, pair.Second, 33);
        return double.RadiansToDegrees(stations.Max(s => s.Measure.NormalAngleRadians));
    }

    private static BrepFaceId Lower(Brep body) =>
        new(Enumerable.Range(0, body.Faces.Length).Single(i => body.Faces[i].NurbsForm.ControlPoints[0].Y == 0));

    private static Brep TangentPanels()
    {
        double[] cubic = [0, 0, 0, 0, 1, 1, 1, 1];
        double[] rise = [.2, .6, .6, .2];
        double[] edge = [0, .5, -.5, 0];
        var lower = new Point3d[12];
        var upper = new Point3d[8];
        for (var i = 0; i < 4; i++)
        {
            // The native quadratic loft interpolates its middle section at the half station.
            var middle = 2 * rise[i] - .5 * edge[i];
            lower[i] = new(i, 0, 0);
            lower[4 + i] = new(i, .5, middle);
            lower[8 + i] = upper[i] = new(i, 1, edge[i]);
            upper[4 + i] = new(i, 1.5, 2 * edge[i] - middle);
        }
        var a = new BSplineSurface(2, 3, lower, Quadratic, cubic);
        var b = new BSplineSurface(1, 3, upper, [0, 0, 1, 1], cubic);
        return BrepStitcher.IntoShell([Sheet(a), Sheet(b)], 1e-6).Body;

        static Brep Sheet(BSplineSurface panel) =>
            BrepPrimitives.CreateRectangularSplineSheet(panel, null).WithTolerance(1e-6);
    }
}
