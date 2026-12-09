// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Analytic fixtures for SolidCore's surface/plane/spline_section.rs.

namespace TedToolkit.Geometry.Tests.SurfaceIntersectionsTests;

internal sealed class TranslatedLoftPlaneSectionTests
{
    private const double Tolerance = 1e-7;
    private static readonly Bounds2d LoftDomain = new(0, 2, 8, 6);
    private static readonly Bounds2d Wide = new(-3, -3, 4, 4);

    /// <summary>Retains all authored profile knots at an interior span or an exact row in either loft direction.</summary>
    [Test]
    [Arguments(false, 3d, 4.25d)]
    [Arguments(true, 2d, 3d)]
    public async Task Should_preserve_the_profile_clock_in_both_loft_directions(bool transpose, double z, double fixedParameter)
    {
        var surface = CreateLoft(transpose);
        var plane = new PlanarSurface3d(new(0, 0, z), new(2, 0, 0), new(1, 1, 0));
        var surfaceDomain = transpose ? new Bounds2d(LoftDomain.V, LoftDomain.U) : LoftDomain;
        var expected = transpose ? surface.CreateIsoCurveAtV(fixedParameter) : surface.CreateIsoCurveAtU(fixedParameter);

        var section = SurfaceIntersections.IntersectSplinePlane(surface, surfaceDomain, plane, Wide, Tolerance);
        var piece = section.Curves.ToArray().Single();

        await Assert.That(section.Points.Length + section.CoincidentSurfaceCells.Length).IsEqualTo(0);
        await Assert.That(piece.Curve.Degree).IsEqualTo(2);
        await Assert.That(piece.Curve.Knots.SequenceEqual(expected.Knots)).IsTrue();
        await Assert.That(piece.PlaneParameters.Knots.SequenceEqual(expected.Knots)).IsTrue();
        await CheckClockAndLifts(piece, surface, plane, expected, fixedParameter, transpose);
    }

    /// <summary>Clips at transverse plane-window crossings while retaining the interior profile knots.</summary>
    [Test]
    public async Task Should_clip_the_exact_clock_to_a_proper_crossing_inside_the_profile_window()
    {
        var surface = CreateLoft(transpose: false);
        var plane = Horizontal(3);
        var window = new Bounds2d(-2, -2, 2, 2);
        var sourceWindow = new Bounds2d(0, 2.2, 8, 5.8);
        var expected = surface.CreateIsoCurveAtU(4.25);

        var section = SurfaceIntersections.IntersectSplinePlane(surface, sourceWindow, plane, window, Tolerance);
        var piece = section.Curves.ToArray().Single();

        await Assert.That(section.Points.Length + section.CoincidentSurfaceCells.Length).IsEqualTo(0);
        await Assert.That(piece.Curve.Degree).IsEqualTo(2);
        await Assert.That(piece.Curve.DomainStart).IsEqualTo(2 + Math.Sqrt(.5)).Within(1e-10);
        await Assert.That(piece.Curve.DomainEnd).IsEqualTo(6 - Math.Sqrt(.5)).Within(1e-10);
        var interiorKnots = piece.Curve.Knots.ToArray().Where(knot => piece.Curve.DomainStart < knot && knot < piece.Curve.DomainEnd).ToArray();
        await Assert.That(interiorKnots.SequenceEqual(new[] { 3d, 3, 4, 4, 5, 5 })).IsTrue();
        await Assert.That(piece.PlaneParameters.ControlPoints.ToArray().All(uv => window.Contains(new(uv.X, uv.Y)))).IsTrue();
        await CheckClockAndLifts(piece, surface, plane, expected, 4.25, transpose: false);
    }

    /// <summary>Retains a grazing window contact and classifies an open multispan loft through the general tracer.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_general_trace_when_the_section_cannot_use_the_exact_path(bool open)
    {
        var surface = CreateLoft(transpose: false, open: open);
        var plane = Horizontal(3);
        var window = open ? Wide : new Bounds2d(-2, -2, 2.5, 2);

        var section = SurfaceIntersections.IntersectSplinePlane(surface, LoftDomain, plane, window, Tolerance);

        await Assert.That(section.TopologyIsResolved).IsFalse();
        await Assert.That(section.Curves.Length).IsGreaterThan(0);
        await Assert.That(section.CoincidentSurfaceCells.Length).IsEqualTo(0);
    }

    /// <summary>Defers adjacent transverse crossings that are too close in the profile clock and in model space.</summary>
    [Test]
    public async Task Should_defer_close_transverse_events_even_when_the_intervening_lobe_is_outside()
    {
        const double h = 2e-8;
        Point2d[] profile = [new(1, 1), new(.5, .75), new(0, 0), new(-h / 2, 0),
            new(-1e-6, 5e-9), new(-h / 2, 1e-8), new(0, 1e-8), new(.5, -.5), new(1, 1)];
        double[] profileKnots = [2, 2, 2, 3, 3, 3 + h, 3 + h, 3 + 2 * h, 3 + 2 * h, 4, 4, 4];
        var controls = new[] { 0d, 2, 6 }.SelectMany(z => profile.Select(p => new Point3d(p.X, p.Y, z))).ToArray();
        var surface = new BSplineSurface(1, 2, controls, [0, 0, 3, 8, 8], profileKnots);
        var first = surface.Evaluate(4.25, 3);
        var second = surface.Evaluate(4.25, 3 + 2 * h);

        await Assert.That(second.OffsetFrom(first).Length).IsLessThan(Tolerance);
        await Assert.That(surface.Evaluate(4.25, 3 + h).X).IsLessThan(-4 * Tolerance);
        await Assert.That(ClaimsResolvedTopology(surface, new(0, 2, 8, 4), Horizontal(3), new(0, -2, 2, 2))).IsFalse();
    }

    /// <summary>Defers a rounded loft station whose tangential shift can move its section inside the plane window.</summary>
    [Test]
    public async Task Should_defer_a_model_displaced_section_despite_a_small_plane_residual()
    {
        const double start = 1e16;
        double[] profileY = [-1, -.5, 0, .5, 1];
        var controls = profileY.Select(y => new Point3d(0, y, -1e-6))
            .Concat(profileY.Select(y => new Point3d(300, y, 2e-6))).ToArray();
        var surface = new BSplineSurface(1, 2, controls, [start, start, start + 100, start + 100],
            [2, 2, 2, 3, 3, 4, 4, 4]);

        // The real plane root is one third along the loft, at X=100. The rounded clock gives X=102.
        await Assert.That(surface.Evaluate(start + 34, 3).X).IsEqualTo(102).Within(1e-10);
        await Assert.That(ClaimsResolvedTopology(surface, new(start, 2, start + 100, 4), Horizontal(0), new(101, -2, 110, 2)))
            .IsFalse();
    }

    /// <summary>Defers a proper final crossing when the trailing interval is numerically zero.</summary>
    [Test]
    public async Task Should_defer_a_short_final_parameter_interval_even_when_its_model_extent_is_large()
    {
        const double lastCrossing = 3;
        const double end = lastCrossing + 5e-13;
        double[] diagonal = [-1, -.5, 0, .5, 1];
        var controls = new[] { 0d, 2 }.SelectMany(z => diagonal.Select(x => new Point3d(x, x, z))).ToArray();
        var surface = new BSplineSurface(1, 2, controls, [0, 0, 2, 2],
            [2, 2, 2, lastCrossing, lastCrossing, end, end, end]);

        await Assert.That(surface.Evaluate(1, lastCrossing).X).IsEqualTo(0).Within(1e-13);
        await Assert.That(surface.Evaluate(1, end).X).IsEqualTo(1).Within(1e-13);
        await Assert.That(ClaimsResolvedTopology(surface, new(0, 2, 2, end), Horizontal(1), new(-2, -2, 0, 2)))
            .IsFalse();
    }

    private static bool ClaimsResolvedTopology(BSplineSurface surface, Bounds2d surfaceDomain, PlanarSurface3d plane, Bounds2d window)
    {
        try
        {
            return SurfaceIntersections.IntersectSplinePlane(surface, surfaceDomain, plane, window, Tolerance).TopologyIsResolved;
        }
        catch (ArithmeticException)
        {
            // The existing general tracer can refuse a section at the available coordinate precision.
            return false;
        }
    }

    private static async Task CheckClockAndLifts(SplinePlaneIntersectionCurve piece, BSplineSurface surface,
        PlanarSurface3d plane, BSplineCurve expected, double fixedParameter, bool transpose)
    {
        await Assert.That(piece.IsCoincidentBoundary).IsFalse();
        await Assert.That(piece.SurfaceParameters.Degree).IsEqualTo(1);
        await Assert.That(piece.SurfaceLiftDeviationBound).IsLessThan(Tolerance);
        await Assert.That(piece.PlaneLiftDeviationBound).IsLessThan(Tolerance);
        var interval = new ParameterInterval(piece.Curve.DomainStart, piece.Curve.DomainEnd);
        foreach (var fraction in new[] { 0d, .16, .4, .67, .9, 1 })
        {
            var t = interval.Evaluate(fraction);
            var point = piece.Curve.Evaluate(t);
            var uv = piece.SurfaceParameters.Evaluate(t);
            var onPlane = piece.PlaneParameters.Evaluate(t);
            await Assert.That((transpose ? uv.Y : uv.X)).IsEqualTo(fixedParameter).Within(1e-13);
            await Assert.That((transpose ? uv.X : uv.Y)).IsEqualTo(t).Within(1e-13);
            await Assert.That(point.OffsetFrom(expected.Evaluate(t)).Length).IsLessThan(1e-10);
            await Assert.That(point.OffsetFrom(surface.Evaluate(uv.X, uv.Y)).Length)
                .IsLessThan(piece.SurfaceLiftDeviationBound + 1e-12);
            await Assert.That(point.OffsetFrom(plane.Evaluate(onPlane.X, onPlane.Y)).Length)
                .IsLessThan(piece.PlaneLiftDeviationBound + 1e-12);
        }
    }

    private static PlanarSurface3d Horizontal(double z) => new(new(0, 0, z), new(1, 0, 0), new(0, 1, 0));

    private static BSplineSurface CreateLoft(bool transpose, bool open = false)
    {
        Point2d[] profile = [new(1, 0), new(1, 1), new(0, 1), new(-1, 1), new(-1, 0),
            new(-1, -1), new(0, -1), new(1, -1), open ? new(1, -.5) : new(1, 0)];
        Point3d[] rows = [new(0, 0, 0), new(1, 0, 2), new(3, 1, 6)];
        double[] loftKnots = [0, 0, 3, 8, 8];
        double[] profileKnots = [2, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 6];
        var controls = new Point3d[rows.Length * profile.Length];
        for (var r = 0; r < rows.Length; r++)
            for (var p = 0; p < profile.Length; p++)
                controls[transpose ? p * rows.Length + r : r * profile.Length + p] =
                    new(rows[r].X + profile[p].X, rows[r].Y + profile[p].Y, rows[r].Z);
        return transpose ? new(2, 1, controls, profileKnots, loftKnots) : new(1, 2, controls, loftKnots, profileKnots);
    }
}
