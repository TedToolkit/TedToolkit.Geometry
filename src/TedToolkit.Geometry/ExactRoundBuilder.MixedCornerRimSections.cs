// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts create_uv_curve_on_face, calc_cross_section_in, and calc_edge_on_extended_edge_with_surfaces.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryReadRimSection(BSplineSurface round, Point2d from, Point2d to, Vector3d axis,
        double tolerance, CancellationToken cancellationToken, out CoonsCornerSide side)
    {
        cancellationToken.ThrowIfCancellationRequested();
        side = default;
        var domain = round.ActiveSurfaceBounds;
        if (!domain.Contains(from) || !domain.Contains(to) || from == to)
            return false;
        var start = round.Evaluate(from.X, from.Y);
        var end = round.Evaluate(to.X, to.Y);
        if (Math.Abs(to.X - from.X) > .01 * domain.Width && Math.Abs(to.Y - from.Y) > .01 * domain.Height &&
            end.OffsetFrom(start).TryNormalizeDirection(out var chord) && axis.TryNormalizeDirection(out var longitudinal) &&
            longitudinal.Cross(chord).TryNormalizeDirection(out var transverse) &&
            TryIntersectRimPlane(round, new(start, chord, transverse), start, end, tolerance, cancellationToken, out side))
            return true;

        var uv = new BSplineCurve(1, [new(from.X, from.Y, 0), new(to.X, to.Y, 0)], [0, 0, 1, 1]);
        var (spatial, _) = round.LiftCurve(uv, tolerance / 16);
        if (!spatial.TryBoundLiftGap(uv, round, out var error, resolution: tolerance / 8, sufficientBound: tolerance,
                cancellationToken: cancellationToken) || error > tolerance)
            return false;
        side = new(spatial, new(round, uv));
        return true;
    }

    private static bool TryIntersectRimPlane(BSplineSurface round, PlanarSurface3d plane, Point3d start, Point3d end,
        double tolerance, CancellationToken cancellationToken, out CoonsCornerSide side)
    {
        side = default;
        try
        {
            var sections = IntersectRimPlane(round, plane, tolerance);
            return TryTrimRimIntersection(sections, round, start, end, tolerance, isFaceSide: false, cancellationToken, out side);
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static SplineSurfaceIntersection IntersectRimPlane(BSplineSurface round, PlanarSurface3d plane, double tolerance)
    {
        var first = plane.GetParameters(round.ControlPoints[0]);
        var low = first;
        var high = first;
        foreach (var control in round.ControlPoints)
        {
            var uv = plane.GetParameters(control);
            low = new(Math.Min(low.X, uv.X), Math.Min(low.Y, uv.Y));
            high = new(Math.Max(high.X, uv.X), Math.Max(high.Y, uv.Y));
        }
        var planeDomain = new Bounds2d(low.X - tolerance, low.Y - tolerance, high.X + tolerance, high.Y + tolerance);
        return SurfaceIntersections.IntersectSplines(round, round.ActiveSurfaceBounds,
            plane.CreatePatch(planeDomain), planeDomain, tolerance);
    }

    private static bool TryReadContinuedRimSide(BrepFace retained, CertifiedSurfaceSidesExtension extension,
        Point3d start, Point3d end, double tolerance, CancellationToken cancellationToken, out CoonsCornerSide side)
    {
        side = default;
        cancellationToken.ThrowIfCancellationRequested();
        var reach = 2 * end.OffsetFrom(start).Length;
        if (!(reach > 0 && double.IsFinite(reach)) || ReadContinuedRimSupport(extension) is not { } continued)
            return false;
        var face = retained.Surface;
        var domain = face.ActiveSurfaceBounds;
        if (!Holds(start) || !Holds(end))
        {
            var own = Brep.ContinueCornerFaceSupport(retained, reach, cancellationToken, CertifiedSurfaceContinuation.Natural);
            if (ReadContinuedRimSupport(own) is not { } grown)
                return false;
            face = grown;
            domain = own.Domain;
        }

        var sections = SurfaceIntersections.IntersectSplines(face, domain, continued, extension.Domain, tolerance);
        return TryTrimRimIntersection(sections, face, start, end, tolerance, isFaceSide: true, cancellationToken, out side);

        bool Holds(Point3d point) => face.TryDropPoint(point, out var hit) && hit.Distance <= tolerance;
    }

    private static BSplineSurface? ReadContinuedRimSupport(CertifiedSurfaceSidesExtension extension) =>
        extension.Failure.HasValue ? null : extension.Surface switch
        {
            BSplineSurface spline => spline,
            PeriodicSplineSurface3d { Spline: BSplineSurface spline } => spline,
            PlanarSurface3d plane => plane.CreatePatch(extension.Domain),
            _ => null,
        };

    private static bool TryTrimRimIntersection(SplineSurfaceIntersection intersections, BSplineSurface support,
        Point3d start, Point3d end, double tolerance, bool isFaceSide, CancellationToken cancellationToken, out CoonsCornerSide side)
    {
        side = default;
        if (!TrySelectRimIntersection(intersections, start, end, tolerance, cancellationToken, out var hit, out var interval,
                out var reverse))
            return false;
        side = SliceRimSide(hit.Curve, hit.FirstParameters, support, interval, reverse, isFaceSide);
        return true;
    }

    private static bool TrySelectRimIntersection(SplineSurfaceIntersection intersections, Point3d start, Point3d end,
        double tolerance, CancellationToken cancellationToken, [NotNullWhen(true)] out SplineSurfaceIntersectionCurve? section,
        out ParameterInterval sectionInterval, out bool reversed)
    {
        section = null;
        sectionInterval = default;
        reversed = false;
        if (!intersections.Overlaps.IsEmpty)
            return false;
        var leastLength = double.PositiveInfinity;
        foreach (var hit in intersections.Curves)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var curve = hit.Curve;
            var domain = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
            if (!TryLocate(start, out var from) || !TryLocate(end, out var to) || from == to)
                continue;
            var interval = new ParameterInterval(from, to);
            var length = curve.GetArcLength(interval);
            if (length >= leastLength)
                continue;
            section = hit;
            sectionInterval = interval;
            reversed = from > to;
            leastLength = length;

            bool TryLocate(Point3d point, out double parameter)
            {
                parameter = domain.Min;
                if (curve.Evaluate(parameter).OffsetFrom(point).Length <= tolerance)
                    return true;
                parameter = domain.Max;
                if (curve.Evaluate(parameter).OffsetFrom(point).Length <= tolerance)
                    return true;
                if (curve.DropPoint(point, new(CurvePointQuery.Intersect, tolerance), domain).Solution is not { } found ||
                    found.Distance > tolerance)
                    return false;
                parameter = found.Parameters.Min;
                return true;
            }
        }
        return section is not null;
    }
}
