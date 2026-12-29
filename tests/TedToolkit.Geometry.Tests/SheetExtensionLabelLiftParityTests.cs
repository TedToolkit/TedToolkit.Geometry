// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Applies trim_extend/curved.rs::moved_edge_gap to the exact SurfOfExtrusion
// net in query/curve_surface_gap.rs::net_to_surface_bound.

namespace TedToolkit.Geometry.Tests;

internal sealed class SheetExtensionLabelLiftParityTests
{
    private static readonly BrepFaceId Face = new(0);
    private static readonly Bounds2d Box = new(0, 0, 16, 10);
    private const double Tol = 1e-6;

    [Test]
    public async Task Should_prove_the_edge_between_stations_on_an_exact_extrusion()
    {
        var edge = Rail(0);
        foreach (var height in new[] { 0d, .0001 })
        {
            var form = Extrude(height);
            var sheet = Sheet(form.Spline, form.FaceLabel);
            for (var i = 0; i <= 64; i++)
            {
                var actual = form.Spline.Evaluate(i / 4d, 7);
                await Assert.That(actual.OffsetFrom(edge.Evaluate(i / 64d)).Length).IsLessThan(Tol / 10);
            }

            await Assert.That(form.Spline.Evaluate(8.34, 7).Z).IsEqualTo(2 * height / 3).Within(1e-12);
            var expected = height == 0 ? MovedSheetEdgeWitness.WithinTolerance : MovedSheetEdgeWitness.PastTolerance;
            await Assert.That(sheet.GetMovedSheetEdgeWitness(Face, edge)).IsEqualTo(expected);
        }
    }

    [Test]
    public async Task Should_close_at_body_tolerance_and_leave_a_broken_piece_open()
    {
        var form = Extrude(0);
        var sheet = Sheet(form.Spline, form.FaceLabel);
        await Assert.That(sheet.GetMovedSheetEdgeWitness(Face, Rail(Tol / 2))).IsEqualTo(MovedSheetEdgeWitness.WithinTolerance);
        await Assert.That(sheet.GetMovedSheetEdgeWitness(Face, Rail(2 * Tol))).IsEqualTo(MovedSheetEdgeWitness.PastTolerance);
        var broken = BSplineCurve.FromControlNet(1,
            [new(0, 7, 0), new(8, 7, 0), new(8, 7, 1), new(16, 7, 1)], [0, 0, .5, .5, 1, 1]);
        await Assert.That(sheet.GetMovedSheetEdgeWitness(Face, broken)).IsEqualTo(MovedSheetEdgeWitness.Unproved);
    }

    [Test]
    public async Task Should_leave_a_stale_definition_a_subrectangle_and_a_changed_clock_unproved()
    {
        var form = Extrude(0);
        var edge = Rail(0);
        var other = Extrude(1e-12);
        var limited = new Bounds2d(0, 0, 16, 5);
        var swapped = form.FaceLabel.Extrusion.ToMappedSplineForm(Box, swapAxes: true);
        var circular = new LinearExtrusionSurface3d(new Circle3d(Frame3d.Identity, 5), new(0, 0, 1))
            .ToMappedSplineForm(new(0, 0, 1, 1));
        foreach (var sheet in new[]
        {
            Sheet(form.Spline, other.FaceLabel),
            Sheet(form.Spline, form.FaceLabel, limited),
            Sheet(form.Spline, form.FaceLabel with { AnalyticDomain = limited }),
            Sheet(swapped.Spline, swapped.FaceLabel),
            Sheet(circular.Spline, circular.FaceLabel),
            Sheet(form.Spline, new OffsetFaceDefinition(form.Spline, 1, .001)),
        })
            await Assert.That(sheet.GetMovedSheetEdgeWitness(Face, edge)).IsEqualTo(MovedSheetEdgeWitness.Unproved);
    }

    private static Brep Sheet(BSplineSurface support, IBrepFaceLabel label, Bounds2d? domain = null) =>
        BrepPrimitives.CreateSurfaceSheetCore(support, domain, label, Tol, false, null, out _);

    private static BSplineCurve Rail(double z) =>
        new LineSegment3d(new(0, 7, z), new(16, 7, z)).ToBSplineCurve();

    // The raised cubic basis has support [8.30, 8.38], between checks at 8.25 and 8.50.
    private static LinearExtrusionSplineForm Extrude(double height)
    {
        double[] knots = [0, 0, 0, 0, 8.30, 8.32, 8.34, 8.36, 8.38, 16, 16, 16, 16];
        var points = new Point3d[knots.Length - 4];
        for (var i = 0; i < points.Length; i++)
            points[i] = new((knots[i + 1] + knots[i + 2] + knots[i + 3]) / 3, 0, knots[i] == 8.30 ? height : 0);
        var generator = new BSplineCurve(3, points, knots);
        return new LinearExtrusionSurface3d(generator, new(0, 1, 0)).ToMappedSplineForm(Box);
    }
}
