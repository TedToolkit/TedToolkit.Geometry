// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ssi/src/lib.rs::proved_curve_kind_survives_curve_fitting and
// translated_2_pow_50_small_square_preserves_rim_through_global_surface_intersect.

namespace TedToolkit.Geometry.Tests;

internal sealed class PinnedSplineIntersectionTests
{
    private static readonly Bounds2d PlaneDomain = new(-3, -3, 3, 3);

    [Test]
    public async Task Should_keep_the_shallow_sphere_section_a_crossing(CancellationToken cancellationToken)
    {
        const double radius = 1000, height = 1e-4, z = radius - height, tolerance = 1e-5;
        var expectedRadius = Math.Sqrt(height * (2 * radius - height));
        var plane = HorizontalPlane(new(0, 0, z));
        var sphere = SurfaceIntersections.PrepareAnalyticIntersectionPatch(SurfaceSplineForm.CreateOnOwnArcs(
            new SphereFaceLabel(Frame3d.Identity, radius), new(0, -Math.PI / 2, Math.Tau, Math.PI / 2)));
        var curves = await Trace(plane, sphere, tolerance, cancellationToken);
        foreach (var piece in curves)
        {
            // The sine of the angle between the normals is below the 1e-3 Hermite direction cutoff.
            await Assert.That(piece.IsTangent).IsFalse();
            await Assert.That(piece.IsCoincidentBoundary).IsFalse();
            await Assert.That(piece.MaximumSampledDeviation).IsLessThan(tolerance);
            var worstShape = 0d;
            var worstLift = 0d;
            for (var i = 0; i <= 400; i++)
            {
                var t = Station(piece.Curve, i, 400);
                var p = piece.Curve.Evaluate(t);
                worstShape = Math.Max(worstShape, Math.Max(Math.Abs(p.Z - z), Math.Abs(double.Hypot(p.X, p.Y) - expectedRadius)));
                worstLift = Math.Max(worstLift, Gap(p, Lift(plane.Surface, piece.FirstParameters, t)));
                worstLift = Math.Max(worstLift, Gap(p, Lift(sphere.Surface, piece.SecondParameters, t)));
            }
            await Assert.That(worstShape).IsLessThan(tolerance);
            await Assert.That(worstLift).IsLessThan(tolerance);
        }
    }

    [Test]
    public async Task Should_preserve_the_tangent_line_of_the_unit_cylinder(CancellationToken cancellationToken)
    {
        var plane = SurfaceIntersections.PrepareAnalyticIntersectionPatch(
            new PlanarSurface3d(new(1, 0, 0), new(0, 1, 0), new(0, 0, 1)), PlaneDomain);
        var cylinder = SurfaceIntersections.PrepareAnalyticIntersectionPatch(SurfaceSplineForm.CreateOnOwnArcs(
            new CylinderFaceLabel(Frame3d.Identity, 1), new(0, -2, Math.Tau, 2)));
        var curves = await Trace(plane, cylinder, 1e-6, cancellationToken);
        foreach (var piece in curves)
        {
            await Assert.That(piece.IsTangent).IsTrue();
            await Assert.That(piece.IsCoincidentBoundary).IsFalse();
            for (var i = 0; i <= 8; i++)
            {
                var p = piece.Curve.Evaluate(Station(piece.Curve, i, 8));
                await Assert.That(Gap(p, new(1, 0, Math.Clamp(p.Z, -2, 2)))).IsLessThan(1e-6);
            }
        }
    }

    [Test]
    public async Task Should_recognize_the_boundary_of_overlapping_planes(CancellationToken cancellationToken)
    {
        var curves = await Trace(HorizontalPlane(default), HorizontalPlane(new(1, 1, 0)), 1e-6, cancellationToken);
        foreach (var piece in curves)
        {
            // A region boundary can also have parallel normals at every fitted node.
            await Assert.That(piece.IsCoincidentBoundary).IsTrue();
            for (var i = 0; i <= 8; i++)
            {
                var p = piece.Curve.Evaluate(Station(piece.Curve, i, 8));
                await Assert.That(Math.Max(Math.Abs(p.Z), RimGap(p.X, p.Y, -2, 3))).IsLessThan(1e-6);
            }
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_retain_all_four_sides_of_the_tiny_coincident_square(bool translated)
    {
        var x = translated ? Math.ScaleB(1d, 50) : 0d;
        var side = Math.ScaleB(1d, -22);
        var xTolerance = Math.Max(4 * Math.ScaleB(1d, -52) * x, 1e-12);
        var square = new BSplineSurface(1, 1,
            [new(x, 0, 0), new(x, 0, side), new(x, side, 0), new(x, side, side)],
            [0, 0, 1, 1], [0, 0, 1, 1], [1, 1, 1, 1]);
        var domain = new Bounds2d(0, 0, 1, 1);
        var hit = SurfaceIntersections.IntersectSplines(square, domain, square, domain, Math.ScaleB(1d, -32));
        await Assert.That(hit.Overlaps.Length).IsEqualTo(1);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        // Rust returns four RegionBoundary curves. IntersectSplines joins the four sides in one closed spline.
        var rim = hit.Curves.ToArray().Single();
        await Assert.That(rim.Kind).IsEqualTo(SplineSectionKind.CoincidentBoundary);
        var breaks = rim.Curve.Knots.ToArray().Distinct().ToArray();
        var ends = breaks.Select(t => rim.Curve.Evaluate(t)).ToArray();
        await Assert.That(Gap(ends[0], ends[^1])).IsLessThanOrEqualTo(1e-12);
        foreach (var y in new[] { 0d, side })
        foreach (var z in new[] { 0d, side })
            await Assert.That(ends.Min(p => Gap(p, new(x, y, z)))).IsLessThanOrEqualTo(1e-12);

        // At x=0 the pin also runs its 400-interval lift check. A 1600-interval grid includes both sample sets.
        var intervals = translated ? 64 : 1600;
        var trims = new[] { rim.FirstParameters, rim.SecondParameters };
        var visited = new HashSet<(int Axis, bool Upper)>();
        for (var j = 1; j < breaks.Length; j++)
        {
            var worstX = 0d;
            var worstYz = 0d;
            for (var i = 0; i <= intervals; i++)
            {
                var t = breaks[j - 1] + (breaks[j] - breaks[j - 1]) * ((double)i / intervals);
                var p = rim.Curve.Evaluate(t);
                worstX = Math.Max(worstX, Math.Abs(p.X - x));
                worstYz = Math.Max(worstYz, RimGap(p.Y, p.Z, 0, side));
                if (Math.Abs(p.Y - side / 2) < side / 4)
                    visited.Add((2, p.Z > side / 2));
                if (Math.Abs(p.Z - side / 2) < side / 4)
                    visited.Add((1, p.Y > side / 2));
                foreach (var uv in trims)
                {
                    var lifted = Lift(square, uv, t);
                    worstX = Math.Max(worstX, Math.Abs(p.X - lifted.X));
                    worstYz = Math.Max(worstYz, Math.Max(Math.Abs(p.Y - lifted.Y), Math.Abs(p.Z - lifted.Z)));
                }
            }
            await Assert.That(worstX).IsLessThanOrEqualTo(xTolerance);
            await Assert.That(worstYz).IsLessThanOrEqualTo(1e-12);
        }
        await Assert.That(visited.Count).IsEqualTo(4);
        if (!translated)
        {
            await Assert.That(rim.FirstLiftDeviationBound).IsLessThan(1e-10);
            await Assert.That(rim.SecondLiftDeviationBound).IsLessThan(1e-10);
        }
    }

    private static PreparedSplineIntersectionPatch HorizontalPlane(Point3d origin) =>
        SurfaceIntersections.PrepareAnalyticIntersectionPatch(new PlanarSurface3d(origin, new(1, 0, 0), new(0, 1, 0)), PlaneDomain);

    private static async Task<FittedSplineIntersectionTrace[]> Trace(PreparedSplineIntersectionPatch a,
        PreparedSplineIntersectionPatch b, double tolerance, CancellationToken cancellationToken)
    {
        var ok = SurfaceIntersections.TryIntersectSplineTraces(a, b, tolerance, out var hit, cancellationToken);
        await Assert.That(ok).IsTrue();
        var pieces = hit!.Curves.ToArray();
        await Assert.That(pieces.Length).IsGreaterThan(0);
        return pieces;
    }

    private static Point3d Lift(BSplineSurface surface, BSplineCurve parameters, double t)
    {
        var domain = new Bounds2d(surface.DomainU.Start, surface.DomainV.Start, surface.DomainU.End, surface.DomainV.End);
        var p = parameters.Evaluate(t);
        var uv = new Point2d(p.X, p.Y);
        if (!domain.Contains(uv, 1e-12))
            throw new InvalidOperationException($"UV {uv} lies outside {domain} at station {t:R}.");
        uv = domain.Clamp(uv);
        return surface.Evaluate(uv.X, uv.Y);
    }

    private static double Station(BSplineCurve curve, int index, int count) =>
        curve.DomainStart + (curve.DomainEnd - curve.DomainStart) * ((double)index / count);

    private static double Gap(Point3d p, Point3d q) => double.Hypot(double.Hypot(p.X - q.X, p.Y - q.Y), p.Z - q.Z);

    private static double RimGap(double u, double v, double low, double high)
    {
        var half = (high - low) / 2;
        var center = low + half;
        return Math.Abs(Math.Max(Math.Abs(u - center), Math.Abs(v - center)) - half);
    }
}
