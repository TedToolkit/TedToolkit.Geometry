// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the zero-residual labels in query/curve_surface_gap.rs::net_to_surface_bound
// to trim_extend/curved.rs::moved_edge_gap and the public sheet witness.

namespace TedToolkit.Geometry.Tests;

internal sealed class SheetExtensionAnalyticSupportParityTests
{
    private static readonly BrepFaceId Face = new(0);
    private static readonly Bounds2d Patch = new(-.81, .18, .92, 1.1);
    private const double Tol = 1e-6;

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_verify_the_trimmed_quarter_chart_for_a_sphere_or_a_phased_torus(bool sphere)
    {
        IBrepFaceLabel label = sphere ? new SphereFaceLabel(Frame3d.Identity, 5) :
            new TorusFaceLabel(Frame3d.Identity, 7, 2, -.25);
        var form = SurfaceSplineForm.Create(label, Patch);
        var body = BrepPrimitives.CreateSurfaceSheet(form, Tol);
        var support = form.Spline.Extract(form.ModeledDomain);
        var piece = support.CreateIsoCurveAtU(0);
        await Assert.That(body.GetMovedSheetEdgeWitness(Face, piece)).IsEqualTo(MovedSheetEdgeWitness.WithinTolerance);
        var displaced = support.Transform(Transform3d.Identity.Translate(new(0, 0, 30))).CreateIsoCurveAtU(0);
        await Assert.That(body.GetMovedSheetEdgeWitness(Face, displaced)).IsEqualTo(MovedSheetEdgeWitness.PastTolerance);

        // The support is unchanged. A displacement smaller than the body
        // tolerance still invalidates its provenance, as does a trimmed box.
        var clock = support.ActiveSurfaceBounds;
        var moved = Frame3d.Identity.Translate(new(0, 0, Tol / 8));
        IBrepFaceLabel stale = sphere ? new SphereFaceLabel(moved, 5) : new TorusFaceLabel(moved, 7, 2, -.25);
        var trimmed = new Bounds2d(clock.Min.X, clock.Min.Y, clock.Max.X, clock.V.Midpoint);
        foreach (var changed in new[] { Sheet(support, stale), Sheet(support, label, trimmed) })
            await Assert.That(changed.GetMovedSheetEdgeWitness(Face, piece)).IsEqualTo(MovedSheetEdgeWitness.Unproved);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_preserve_the_profile_clock_and_the_placement_in_both_axis_orders(bool first)
    {
        var line = new LineSegment3d(new(2, 0, 0), new(3, 0, 2));
        var placement = new Transform3d(new(4, -1, 2), new(-2, 0, 0), new(0, 2, 0), new(0, 0, 3));
        RevolutionFaceLabel Turn(bool profileFirst) =>
            new(new(line, default, new(0, 0, 1), placement, profileFirst));
        var range = new ParameterInterval(7, 11);
        var angle = new ParameterInterval(-Math.PI / 2, 0);
        var window = first ? new Bounds2d(range, angle) : new Bounds2d(angle, range);
        var form = SurfaceSplineForm.Create(Turn(first), window);
        var piece = first ? form.Spline.CreateIsoCurveAtV(-.5) : form.Spline.CreateIsoCurveAtU(-.5);
        await Assert.That(piece.DomainStart).IsEqualTo(7d);
        await Assert.That(piece.DomainEnd).IsEqualTo(11d);
        var body = BrepPrimitives.CreateSurfaceSheet(form, Tol);
        await Assert.That(body.GetMovedSheetEdgeWitness(Face, piece)).IsEqualTo(MovedSheetEdgeWitness.WithinTolerance);
        var swapped = Sheet(form.Spline, Turn(!first));
        await Assert.That(swapped.GetMovedSheetEdgeWitness(Face, piece)).IsEqualTo(MovedSheetEdgeWitness.Unproved);
    }

    [Test]
    public async Task Should_leave_unrecoverable_arc_clocks_and_changed_control_nets_unproved()
    {
        var sphere = new SphereFaceLabel(Frame3d.Identity, 5);
        var own = SurfaceSplineForm.CreateOnOwnArcs(sphere, new(.17, .2, 1, 1));
        var arc = own.Spline.CreateIsoCurveAtV(.5);
        await Assert.That(Sheet(own.Spline, sphere).GetMovedSheetEdgeWitness(Face, arc)).IsEqualTo(MovedSheetEdgeWitness.Unproved);

        var standard = SurfaceSplineForm.Create(sphere, Patch).Spline;
        var edge = standard.CreateIsoCurveAtU(0);
        var moved = standard.Transform(Transform3d.Identity.Translate(new(0, 0, Tol / 8)));
        await Assert.That(Sheet(moved, sphere).GetMovedSheetEdgeWitness(Face, edge)).IsEqualTo(MovedSheetEdgeWitness.Unproved);
    }

    private static Brep Sheet(BSplineSurface support, IBrepFaceLabel label, Bounds2d? domain = null) =>
        BrepPrimitives.CreateSurfaceSheetCore(support, domain, label, Tol, false, null, out _);
}
