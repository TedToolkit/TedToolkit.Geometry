// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-kernel/src/nurbs/srf_rebuild.rs::tests over the original UV chart.

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceRefitParityTests
{
    private static BSplineSurface Bent()
    {
        var controls = new Point3d[16];
        for (var i = 0; i < 4; i++)
            for (var j = 0; j < 4; j++)
                controls[4 * i + j] = new(i, j, (i - 1.5) * (j - 1.5) * .25 + (i == 1 && j == 2 ? .5 : 0));
        return new BSplineSurface(3, 3, controls, [0, 0, 0, 0, 2, 2, 2, 2], [1, 1, 1, 1, 4, 4, 4, 4]);
    }

    [Test]
    [Arguments(3, 3, 1, 1)]
    [Arguments(3, 4, 3, 2)]
    public async Task Refit_keeps_the_authored_domain_and_certifies_an_included_space(int du, int dv, int su, int sv)
    {
        var patch = Bent();
        var fitted = patch.RefitUniform(du, dv, su, sv);
        await Assert.That(fitted.ActiveSurfaceBounds).IsEqualTo(patch.ActiveSurfaceBounds);
        await Assert.That(fitted.ControlPointCountU).IsEqualTo(du + su);
        await Assert.That(fitted.ControlPointCountV).IsEqualTo(dv + sv);
        await Assert.That(patch.GetCertifiedDeviationBound(fitted)).IsLessThan(1e-12);
    }

    [Test]
    public async Task A_bilinear_fit_interpolates_the_four_corners_and_loses_the_bend()
    {
        var patch = Bent();
        var fitted = patch.RefitUniform(1, 1, 1, 1);
        await Assert.That(fitted.ControlPoints.Length).IsEqualTo(4);
        foreach (var u in new[] { 0d, 2d })
            foreach (var v in new[] { 1d, 4d })
                await Assert.That(fitted.Evaluate(u, v)).IsEqualTo(patch.Evaluate(u, v));
        await Assert.That(patch.GetCertifiedDeviationBound(fitted)).IsGreaterThan(.01);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Only_exact_poles_collapse_even_when_the_squared_gap_underflows(bool distinct)
    {
        var patch = Bent();
        var net = patch.ControlPoints.ToArray();
        var apex = net[0];
        Array.Fill(net, apex, 0, 4);
        if (distinct)
            net[3] = new Point3d(apex.X, 1e-170, apex.Z);
        var source = new BSplineSurface(3, 3, net, patch.KnotsU, patch.KnotsV);
        var fit = source.RefitUniform(2, 3, 3, 2);
        if (distinct)
            await Assert.That(fit.ControlPoints[4].Y).IsGreaterThan(0d);
        else
            foreach (var point in fit.ControlPoints[..5].ToArray())
                await Assert.That(point).IsEqualTo(apex);
        await Assert.That(fit.ControlPoints[^1]).IsNotEqualTo(fit.ControlPoints[^5]);
    }

    [Test]
    public async Task A_collapsed_sample_grid_and_oversized_certificate_are_refused_before_sampling()
    {
        var source = Bent();
        var narrow = new BSplineSurface(3, 3, source.ControlPoints,
            [1, 1, 1, 1, Math.BitIncrement(1), Math.BitIncrement(1), Math.BitIncrement(1), Math.BitIncrement(1)],
            source.KnotsV);
        await Assert.That(() => narrow.RefitUniform(1, 1, 1, 1)).Throws<ArgumentException>();
        // The source has 300 spans each way. The nine-by-nine fit is cheap but 300² * 4² exceeds the limit.
        var cuts = Enumerable.Range(1, 299).Select(i => i / 300d).ToArray();
        var dense = source.InsertKnotsU(cuts).InsertKnotsV(cuts.Select(x => 1 + x).ToArray());
        await Assert.That(() => dense.RefitUniform(1, 1, 1, 1)).Throws<ArgumentException>()
            .WithMessageMatching("*certificate*");
        await Assert.That(() => source.RefitUniform(1, 1, 1, 1, new(true))).Throws<OperationCanceledException>();
    }
}
