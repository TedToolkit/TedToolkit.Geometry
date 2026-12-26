// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts curved.rs::a_moved_edge_off_its_surface_between_the_points_read_is_refused
// and a_moved_edge_whose_bound_is_stopped_open_is_unproved_not_refused.

namespace TedToolkit.Geometry.Tests;

internal sealed class SheetExtensionWitnessParityTests
{
    private const double Tol = 1e-6;
    private static readonly BrepFaceId Face = new(0);

    [Test]
    public async Task Should_distinguish_a_hidden_bump_from_a_flat_support_after_identical_station_checks()
    {
        var guide = new LineSegment3d(new(0, 5, 0), new(16, 5, 0)).ToBSplineCurve();
        foreach (var bump in new[] { 0d, .0001 })
        {
            var support = NarrowBumpSheet(bump);
            var sheet = BrepPrimitives.CreateSurfaceSheet(support, new(0, 2, 16, 5), Tol);
            var fit = SurfaceGeodesicOffset.Create(support, support.ActiveSurfaceBounds, guide, new(0, 1),
                2, CurveOffsetSide.Left, .1 * Tol);
            await Assert.That(fit.StationCount).IsEqualTo(17);
            await Assert.That(fit.MaximumMidpointError).IsLessThanOrEqualTo(.1 * Tol);
            for (var i = 0; i <= 64; i++)
            {
                var p = fit.Curve.Evaluate(i / 64d);
                await Assert.That(p.OffsetFrom(support.Evaluate(.25 * i, 7)).Length).IsLessThan(.1 * Tol);
            }

            var at = fit.Curve.Evaluate(.52125);
            var top = support.Evaluate(8.34, 7);
            await Assert.That(at.OffsetFrom(new(8.34, 7, 0)).Length).IsLessThan(1e-9);
            await Assert.That(top.Z).IsEqualTo(4 * bump / 9).Within(1e-12);
            var result = sheet.GetMovedSheetEdgeWitness(Face, fit.Curve);
            await Assert.That(result).IsEqualTo(bump == 0 ? MovedSheetEdgeWitness.WithinTolerance :
                MovedSheetEdgeWitness.PastTolerance);
            if (bump != 0)
                await Assert.That(at.OffsetFrom(top).Length).IsGreaterThan(40 * Tol);
        }
    }

    [Test]
    public async Task Should_move_the_trim_inside_its_full_support_and_retain_the_other_three_sides()
    {
        var support = NarrowBumpSheet(0);
        var sheet = BrepPrimitives.CreateSurfaceSheet(support, new(0, 2, 16, 5), Tol);
        var edge = new BrepEdgeId(2);
        var result = sheet.ExtendSheet(edge, 2);
        await Assert.That(result.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        await Assert.That(result.UnprovedMovedPieces).IsEqualTo(0);
        var after = result.Body ?? throw new InvalidOperationException("Missing extended trim.");
        await Assert.That(after.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(after.IsOrientedSheet).IsTrue();
        await Assert.That(ReferenceEquals(after.GetFace(Face).NurbsForm, support)).IsTrue();
        await Assert.That(after.GetFace(Face).Surface.ActiveSurfaceBounds.Max.Y).IsEqualTo(7d).Within(1e-8);
        await Assert.That(sheet.GetFace(Face).Surface.ActiveSurfaceBounds.Max.Y).IsEqualTo(5d);
        var moved = after.GetEdge(edge);
        var point = moved.Curve.Evaluate(moved.Interval.Evaluate(.52125));
        await Assert.That(point.OffsetFrom(new(8.34, 7, 0)).Length).IsLessThan(1e-8);
        var top = after.GetLoop(new(0)).GetTrim(2);
        await Assert.That(moved.Curve.TryBoundLiftGap(top.ParameterCurve, support, out var bound, moved.Interval,
            sufficientBound: Tol) && bound <= Tol).IsTrue();
    }

    [Test]
    public async Task Should_refuse_an_offset_with_an_enclosed_excess_before_building_the_new_trim()
    {
        var sheet = BrepPrimitives.CreateSurfaceSheet(NarrowBumpSheet(.0001), new(0, 2, 16, 5), Tol);
        await Assert.That(() => sheet.ExtendSheet(new(2), 2)).Throws<NotSupportedException>();
        await Assert.That(sheet.GetFace(Face).Surface.ActiveSurfaceBounds.Max.Y).IsEqualTo(5d);
    }

    [Test]
    public async Task Should_bisect_an_arch_below_the_body_tolerance_and_keep_an_open_result_distinct()
    {
        var sheet = BrepPrimitives.CreateSurfaceSheet(NarrowBumpSheet(0), tolerance: Tol);
        const double h = Tol - 1e-12;
        const double c = 1e-9;
        var arch = new BSplineCurve(2, [new(0, 7, h - 64 * c), new(8, 7, h + 64 * c), new(16, 7, h - 64 * c)],
            [0, 0, 0, 1, 1, 1]);
        await Assert.That(sheet.GetMovedSheetEdgeWitness(Face, arch)).IsEqualTo(MovedSheetEdgeWitness.WithinTolerance);
        var interrupted = BSplineCurve.FromControlNet(1,
            [new(0, 7, 0), new(8, 7, 0), new(8, 7, 1), new(16, 7, 1)], [0, 0, .5, .5, 1, 1]);
        await Assert.That(sheet.GetMovedSheetEdgeWitness(Face, interrupted)).IsEqualTo(MovedSheetEdgeWitness.Unproved);
        await Assert.That(() => sheet.GetMovedSheetEdgeWitness(Face, arch, new(true))).Throws<OperationCanceledException>();
    }

    // One Greville site per control makes the untweaked support reproduce (u,v,0).
    // The single raised tensor-product basis lives on [8.30,8.38] x [6.92,7.08].
    private static BSplineSurface NarrowBumpSheet(double bump)
    {
        var u = Clamped(-2, 18, [8.30, 8.32, 8.34, 8.36, 8.38]);
        var v = Clamped(0, 10, [6.92, 6.96, 7.04, 7.08]);
        var net = new List<Point3d>();
        for (var i = 0; i < u.Length - 4; i++)
            for (var j = 0; j < v.Length - 4; j++)
                net.Add(new(Greville(u, i), Greville(v, j), u[i] == 8.30 && v[j] == 6.92 ? bump : 0));
        return new(3, 3, net.ToArray(), u, v);

        static double Greville(double[] t, int i) => (t[i + 1] + t[i + 2] + t[i + 3]) / 3;

        static double[] Clamped(int a, int b, double[] inner)
        {
            double[] knots = [a, a, a, a, .. Enumerable.Range(a + 1, b - a - 1).Select(x => (double)x),
                .. inner, b, b, b, b];
            Array.Sort(knots);
            return knots;
        }
    }
}
