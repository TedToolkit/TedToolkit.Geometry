// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-ops/tests/face_cvs.rs::wavy_wall and
// a_wall_rebuilt_as_a_quadratic_keeps_its_caps_by_following.

namespace TedToolkit.Geometry.Tests;

internal sealed class RefitWallFollowerParityTests
{
    [Test]
    public async Task Should_hold_the_two_straight_rails_and_follow_the_wall_on_both_caps()
    {
        var source = Wave();
        var plan = Wall(source);
        var old = source.GetFace(plan.Face).NurbsForm;
        var (refitted, bounds) = source.RefitSplineFaces([plan], .1);
        var after = refitted ?? throw new InvalidOperationException("The cap trims did not follow the wall.");
        var bound = bounds.Single();
        await Assert.That(bound).IsGreaterThan(0d);
        await Assert.That(bound).IsLessThanOrEqualTo(.1);
        var support = after.GetFace(plan.Face).NurbsForm;
        await Assert.That(bound).IsEqualTo(old.GetCertifiedDeviationBound(support));
        await Assert.That(support.DegreeU).IsEqualTo(1);
        await Assert.That(support.DegreeV).IsEqualTo(2);
        await Assert.That(support.ControlPointCountV).IsEqualTo(6);
        foreach (var point in support.ControlPoints.ToArray())
            await Assert.That(Math.Min(Math.Abs(point.Z), Math.Abs(point.Z - 2))).IsLessThan(1e-12);

        var held = 0;
        var followed = 0;
        foreach (var edge in source.GetFaceEdgeIds(plan.Face))
        {
            var before = source.GetEdge(edge);
            var current = after.GetEdge(edge);
            var same = ReferenceEquals(before.Curve, current.Curve);
            if (same)
                held++;
            else
            {
                followed++;
                await Assert.That(((BSplineCurve)current.Curve).Degree).IsEqualTo(2);
            }
            await Assert.That(after.GetRadialEdgeUses(edge).SequenceEqual(source.GetRadialEdgeUses(edge))).IsTrue();
            var neighbor = source.GetRadialEdgeUses(edge).ToArray().Single(use => use.Face != plan.Face);
            var face = after.GetFace(neighbor.Face);
            await Assert.That(face).IsSameReferenceAs(source.GetFace(neighbor.Face));
            var loop = face.Loops[neighbor.LoopIndex];
            var trim = after.GetLoop(loop).GetTrim(neighbor.TrimIndex);
            var previous = source.GetLoop(loop).GetTrim(neighbor.TrimIndex);
            await Assert.That(ReferenceEquals(trim.ParameterCurve, previous.ParameterCurve)).IsEqualTo(same);
            await Assert.That(after.TryBoundEdgeTrimGap(edge, source.Tolerance, out _)).IsTrue();
        }
        await Assert.That(held).IsEqualTo(2);
        await Assert.That(followed).IsEqualTo(2);
        await Assert.That(after.IsManifoldSolid).IsTrue();
        await Assert.That(after.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(after.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(Math.Abs(after.GetVolume(1e-9) - source.GetVolume(1e-9))).IsLessThanOrEqualTo(bound * 20);
    }

    [Test]
    public async Task Should_report_the_installed_fit_on_a_budget_miss_without_moving_either_cap()
    {
        var source = Wave();
        var plan = Wall(source);
        var before = source.GetFace(plan.Face).NurbsForm;
        var miss = source.RefitSplineFaces([plan], 1e-10);
        await Assert.That(miss.Body).IsNull();
        await Assert.That(miss.DeviationBounds[0]).IsGreaterThan(1e-10);
        var retry = source.RefitSplineFaces([plan], miss.DeviationBounds[0]);
        await Assert.That(retry.Body).IsNotNull();
        await Assert.That(retry.DeviationBounds.Single()).IsEqualTo(miss.DeviationBounds[0]);
        await Assert.That(source.GetFace(plan.Face).NurbsForm).IsSameReferenceAs(before);
        await Assert.That(source.CheckTopology().Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_keep_the_cap_boundary_in_its_plane_after_an_interior_edit()
    {
        var solid = Wave();
        var wall = Wall(solid);
        var exact = solid.RefitSplineFaces([new(wall.Face, 2, 3, 1, 1)], 1e-6).Body ??
            throw new InvalidOperationException("Missing elevated wall.");
        var point = exact.GetFace(wall.Face).NurbsForm.ControlPoints[5];
        var deformed = exact.WithFaceControlPointMoves(wall.Face, [new(new(1, 1), point with { Z = point.Z + .5 })]);
        // nurbs/srf_rebuild.rs:5–11. The column fits interpolate their ends
        // and so the interior control cannot affect the cap's boundary fit.
        var miss = deformed.RefitSplineFaces([wall], 1e-10);
        await Assert.That(miss.Body).IsNull();
        await Assert.That(miss.DeviationBounds[0]).IsGreaterThan(.1);
        var installed = deformed.RefitSplineFaces([wall], 10).Body ??
            throw new InvalidOperationException("The end rows stayed on their supports.");
        var surface = installed.GetFace(wall.Face).NurbsForm;
        var controls = surface.ControlPoints.ToArray();
        for (var i = 0; i < controls.Length; i++)
            await Assert.That(controls[i].Z).IsEqualTo(i < surface.ControlPointCountV ? 0d : 2d).Within(1e-12);
    }

    [Test]
    public async Task Should_refuse_a_fit_outside_the_cap_chart_before_reporting_an_insufficient_budget()
    {
        var solid = Wave(tight: true);
        var wall = Wall(solid);
        var original = solid.GetFace(wall.Face).NurbsForm;
        var fit = original.RefitWithHeldBoundaries(1, 2, 1, 4,
            SurfaceBoundarySides.MinimumV | SurfaceBoundarySides.MaximumV, 10).Surface ??
            throw new InvalidOperationException("Missing fitted wall.");
        // The authored profile has X = 4t³ and the cap's chart starts at X=0.
        // The first two free quadratic X controls are -1/64 and 9/64.
        // At 1/24 the fitted edge itself passes outside by 1/384, despite
        // staying on the infinite plane and meeting both held rails.
        var x = Math.Min(fit.Evaluate(0, 1d / 24).X, fit.Evaluate(0, 23d / 24).X);
        await Assert.That(x).IsEqualTo(-1d / 384).Within(1e-10);
        await Assert.That(x).IsLessThan(-solid.Tolerance);
        await Assert.That(() => solid.RefitSplineFaces([wall], 1e-10)).Throws<NotSupportedException>()
            .WithMessageMatching("*cannot follow*");
        await Assert.That(() => solid.RefitSplineFaces([wall], 10)).Throws<NotSupportedException>()
            .WithMessageMatching("*cannot follow*");
        await Assert.That(solid.GetFace(wall.Face).NurbsForm).IsSameReferenceAs(original);
    }

    private static BrepFaceRefitPlan Wall(Brep source)
    {
        var id = Enumerable.Range(0, source.Faces.Length)
            .Single(i => source.Faces[i].NurbsForm is { DegreeU: 1, DegreeV: 3 });
        return new(new(id), 1, 2, 1, 4);
    }

    private static Brep Wave(bool tight = false)
    {
        var wave = new BSplineCurve(3, [default, new(tight ? 0 : 1, 2, 0), new(tight ? 0 : 3, 2, 0), new(4, 0, 0)],
            [0, 0, 0, 0, 1, 1, 1, 1]);
        return BrepPrimitives.CreateExtrusion([wave, new LineSegment3d(new(4, 0, 0), default)], new(0, 0, 1), 2);
    }
}
