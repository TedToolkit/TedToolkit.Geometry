// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Geometric control for solidcore-ops/src/extend.rs::all_along and
// solidcore/src/topology/brep/trim_extend/curved.rs::trimmed on a variable-rate chart.

namespace TedToolkit.Geometry.Tests;

internal sealed class SheetVariableTrimParityTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_carry_the_curved_rim_the_same_distance_at_every_station_when_the_growth_rates_vary(bool swapped)
    {
        // S(u,v) = (4u, (2+2u)v, 2u²). At v=0 the perpendicular geodesics are
        // straight generators parallel to Y. The target y=1 is the curved trim
        // v = 1 / (2+2u). A midpoint-only edit gives y=2/3 and 4/3 at the ends.
        var support = new BSplineSurface(2, 1, [
            new(0, -2, 0), new(0, 2, 0),
            new(2, -3, 0), new(2, 3, 0),
            new(4, -4, 2), new(4, 4, 2)],
            [0, 0, 0, 1, 1, 1], [-1, -1, 1, 1]);
        if (swapped)
            support = support.SwapUV();
        var domain = swapped ? new Bounds2d(-1, 0, 0, 1) : new(0, -1, 1, 0);
        var face = new BrepFaceId(0);
        var picked = new BrepEdgeId(swapped ? 1 : 2);
        const double tol = 1e-5;
        var source = BrepPrimitives.CreateSurfaceSheet(support, domain, tol)
            .WithFaceMassAttribute(face, new(2, 1)).WithEdgeMassAttribute(picked, new(3, 2));
        var outcome = source.ExtendSheet(picked, 1);
        await Assert.That(outcome.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        var grown = outcome.Body ?? throw new InvalidOperationException("Missing measured trim.");
        await Assert.That(grown.IsOrientedSheet).IsTrue();
        await Assert.That(grown.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(grown.Faces.Length).IsEqualTo(1);
        await Assert.That(grown.Edges.Length).IsEqualTo(4);
        await Assert.That(grown.GetFace(face).MassAttribute).IsEqualTo(source.GetFace(face).MassAttribute);
        await Assert.That(grown.GetEdge(picked).MassAttribute).IsEqualTo(source.GetEdge(picked).MassAttribute);
        var moved = grown.GetEdge(picked);
        for (var i = 0; i <= 16; i++)
        {
            var point = moved.Curve.Evaluate(moved.Interval.Evaluate(i / 16d));
            await Assert.That(point.Y).IsEqualTo(1d).Within(tol);
            await Assert.That(point.Z).IsEqualTo(point.X * point.X / 8).Within(tol);
        }
        var a = moved.Curve.Evaluate(moved.Interval.Min);
        var b = moved.Curve.Evaluate(moved.Interval.Max);
        await Assert.That(Math.Abs(a.X - b.X)).IsEqualTo(4d).Within(tol);
        await Assert.That(source.GetFace(face).Surface.ActiveSurfaceBounds).IsEqualTo(domain);
        await Assert.That(grown.GetFace(face).Surface.ActiveSurfaceBounds).IsEqualTo(support.ActiveSurfaceBounds);
        for (var i = 0; i < 4; i++)
        {
            var use = grown.GetLoop(new(0)).GetTrim(i);
            var edge = grown.GetEdge(use.Edge ?? throw new InvalidOperationException("Unexpected collapsed side."));
            var proved = edge.Curve.TryBoundLiftGap(use.ParameterCurve, support, out var bound,
                edge.Interval, sufficientBound: tol);
            await Assert.That(proved && bound <= tol).IsTrue();
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_prefer_the_uniform_offset_over_the_center_sample_on_a_whole_variable_side(bool swap)
    {
        var spline = new BSplineSurface(2, 1,
            [new(0, -2, 0), new(0, 0, 0), new(2, -3, 0), new(2, 0, 0), new(4, -4, 2), new(4, 0, 2)],
            [0, 0, 0, 1, 1, 1], [-1, -1, 0, 0]);
        var sheet = BrepPrimitives.CreateSurfaceSheet(swap ? spline.SwapUV() : spline, tolerance: 1e-5);
        var edge = new BrepEdgeId(swap ? 1 : 2);
        var along = sheet.ExtendSheetMeasured(edge, 1);
        var middle = sheet.ExtendSheetMeasured(edge, 1, SheetExtensionMeasure.AtMiddle);
        await Assert.That(along.MiddleOnly).IsNull();
        var offset = along.Result.Body ?? throw new InvalidOperationException("Missing geodesic offset.");
        var baseline = middle.Result.Body ?? throw new InvalidOperationException("Missing midpoint extension.");
        var plain = sheet.ExtendSheet(edge, 1).Body ?? throw new InvalidOperationException("Missing default extension.");
        var before = baseline.GetEdge(edge);
        var fitted = offset.GetEdge(edge);
        var defaultEdge = plain.GetEdge(edge);
        await Assert.That(offset.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(Math.Abs(before.Curve.Evaluate(before.Interval.Min).Y - 1)).IsGreaterThan(.25);
        for (var i = 0; i <= 16; i++)
        {
            var t = i / 16d;
            await Assert.That(fitted.Curve.Evaluate(fitted.Interval.Evaluate(t)).Y).IsEqualTo(1d).Within(sheet.Tolerance);
            await Assert.That(defaultEdge.Curve.Evaluate(defaultEdge.Interval.Evaluate(t)).Y).IsEqualTo(1d).Within(sheet.Tolerance);
        }
    }

    [Test]
    public async Task Should_refuse_a_piece_running_past_the_available_support_without_widening_the_source()
    {
        var wall = new BSplineSurface(2, 1,
            [new(0, -2, 0), new(0, 2, 0), new(2, -3, 0), new(2, 3, 0), new(4, -4, 2), new(4, 4, 2)],
            [0, 0, 0, 1, 1, 1], [-1, -1, 1, 1]);
        var body = BrepPrimitives.CreateSurfaceSheet(wall, new(0, -1, 1, 0));
        await Assert.That(() => body.ExtendSheet(new(2), 2.5)).Throws<NotSupportedException>();
        await Assert.That(body.GetFace(new(0)).Surface.ActiveSurfaceBounds.Max.Y).IsEqualTo(0d);
    }
}
