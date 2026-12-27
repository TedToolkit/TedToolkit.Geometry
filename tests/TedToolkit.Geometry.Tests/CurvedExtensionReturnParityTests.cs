// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts kernel-solidcore/src/surface_extend.rs::cylinder_strip and
// a_tangent_extension_of_the_issues_strip_runs_off_flat_at_every_distance (#34728).

namespace TedToolkit.Geometry.Tests;

internal sealed class CurvedExtensionReturnParityTests
{
    [Test]
    [Arguments(15d)]
    [Arguments(26d)]
    [Arguments(30d)]
    [Arguments(40d)]
    public async Task Should_run_flat_past_the_rational_quarter_turn_without_an_unchecked_contact(double distance)
    {
        var sheet = BrepPrimitives.CreateSurfaceSheet(Quarter());
        var proposed = sheet.ExtendSheetFeature(new(1), distance, SheetExtensionMode.Tangent).Result;
        await Assert.That(proposed.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        await Assert.That(proposed.ReturnCheck == SheetExtensionReturnStatus.Clear).IsTrue();
        var body = proposed.Body ?? throw new InvalidOperationException("Expected a continued cylinder strip.");
        await Assert.That(body.Faces.Length).IsEqualTo(1);
        await Assert.That(body.CheckTopology().Length).IsEqualTo(0);
        var chart = body.GetFace(new(0)).NurbsForm;
        var end = chart.Evaluate(chart.DomainU.End, .5);
        await Assert.That(end.X).IsEqualTo(-distance).Within(1e-6);
        await Assert.That(end.Y).IsEqualTo(10d).Within(1e-6);
        await Assert.That(end.Z).IsEqualTo(10d).Within(1e-6);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(20 * (5 * Math.PI + distance)).Within(1e-6);
    }

    [Test]
    public async Task Should_check_the_actual_side_and_preserve_the_rational_source_before_certifying_clearance()
    {
        var sheet = BrepPrimitives.CreateSurfaceSheet(Quarter().ReverseU().SwapUV());
        var side = new BrepEdgeId(0);
        var proposal = sheet.ExtendSheet(side, 26, CertifiedSurfaceContinuation.Ruled);
        var grown = proposal.Body ?? throw new InvalidOperationException("Expected a minimum-V strip.");
        await Assert.That(sheet.CheckSheetExtensionReturn(side, proposal, CertifiedSurfaceContinuation.Ruled))
            .IsEqualTo(SheetExtensionReturnStatus.Clear);
        var chart = grown.GetFace(new(0)).NurbsForm;
        await Assert.That(chart.Evaluate(.5, chart.DomainV.Start).X).IsEqualTo(-26d).Within(1e-6);
        var weights = chart.Weights.ToArray();
        weights[^2] *= .75;
        var changed = new BSplineSurface(chart.DegreeU, chart.DegreeV, chart.ControlPoints, chart.KnotsU, chart.KnotsV, weights);
        var other = proposal with { Body = BrepPrimitives.CreateSurfaceSheet(changed) };
        await Assert.That(sheet.CheckSheetExtensionReturn(side, other, CertifiedSurfaceContinuation.Ruled))
            .IsEqualTo(SheetExtensionReturnStatus.SelfCrossingUnchecked);
        await Assert.That(() => sheet.CheckSheetExtensionReturn(side, proposal,
            CertifiedSurfaceContinuation.Ruled, new(true))).Throws<OperationCanceledException>();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_separating_plane_when_neither_world_coordinate_separates_the_strip(bool reverse)
    {
        // Orthogonal radius and height vectors of length 25 give a tilted
        // cylinder. Every coordinate varies along its seam. The tangent
        // continuation moves both end poles by (-9,-12,0).
        var chart = Quarter();
        var tilted = new BSplineSurface(2, 1,
            [new(15, 20, 0), new(27, 11, 20), new(-1, 32, 15), new(11, 23, 35),
                new(-16, 12, 15), new(-4, 3, 35)], chart.KnotsU, chart.KnotsV, chart.Weights);
        var source = BrepPrimitives.CreateSurfaceSheet(reverse ? tilted.ReverseU().SwapUV() : tilted);
        var side = new BrepEdgeId(reverse ? 0 : 1);
        var growth = source.ExtendSheetFeature(side, 15, SheetExtensionMode.Tangent).Result;
        await Assert.That(growth.ReturnCheck).IsEqualTo(SheetExtensionReturnStatus.Clear);
        var grown = growth.Body ?? throw new InvalidOperationException("Expected a tangent strip on the rotated cylinder.");
        var surface = grown.GetFace(new(0)).NurbsForm;
        var end = reverse ? surface.Evaluate(.5, surface.DomainV.Start) : surface.Evaluate(surface.DomainU.End, .5);
        await Assert.That(end.OffsetFrom(new(-19, -4.5, 25)).Length).IsLessThan(1e-6);
    }

    private static BSplineSurface Quarter()
    {
        var w = Math.Sqrt(.5);
        return new(2, 1,
            [new(10, 0, 0), new(10, 0, 20), new(10, 10, 0), new(10, 10, 20),
                new(0, 10, 0), new(0, 10, 20)], [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], [1, 1, w, w, 1, 1]);
    }
}
