// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts fillet_geom/tangent_end_rib.rs::tangent_end_rib_with and error/blend/rib.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>The point being projected during initialization of a tangent end rib.</summary>
public enum TangentRibPoint
{
    /// <summary>The endpoint on the opposite rail.</summary>
    OtherEnd,
    /// <summary>The intermediate point where the rib passes to the next face.</summary>
    Stop,
    /// <summary>The endpoint where the fillet touches the end surface.</summary>
    TangentEnd,
}

/// <summary>A point for which the fillet or end surface supplied no foot.</summary>
public readonly record struct TangentRibDropFailure(TangentRibPoint Point, bool OntoEndSurface, double Tolerance);

/// <summary>A straight end rib and its paired trim lines, all using parameters from zero to one.</summary>
public sealed record StraightTangentRib(LineSegment3d Curve, Line2d FilletTrim, Line2d EndTrim, double Bound);

public static partial class ExactRoundBuilder
{
    /// <summary>Constructs the straight, linear-parameter end rib of two transverse affine spline charts.</summary>
    /// <remarks>Both rail ends locate the section direction of the fillet. With a stop, the other rail end
    /// need only lie on the fillet. The stop terminates the rib strictly between the rails.
    /// A refused point drop identifies the point, surface and tolerance. A successful drop too far from
    /// the surface, an unsupported chart, or a failed whole-curve bound returns false without a drop failure.</remarks>
    public static bool TryCreateStraightTangentRib(ISurface3d fillet, ISurface3d end, Point3d tangentEnd,
        Point3d otherEnd, [NotNullWhen(true)] out StraightTangentRib? rib, out TangentRibDropFailure? failure,
        Point3d? stop = null, bool reverse = false, double tolerance = 1e-5)
    {
        ArgumentNullException.ThrowIfNull(fillet);
        ArgumentNullException.ThrowIfNull(end);
        if (!double.IsFinite(tolerance) || tolerance <= 0)
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        rib = null;
        failure = null;
        if (!TryGetChart(fillet, out var domain) || !TryGetChart(end, out _) ||
            !Drop(fillet, tangentEnd, TangentRibPoint.TangentEnd, false, out var start, ref failure) ||
            !Drop(end, tangentEnd, TangentRibPoint.TangentEnd, true, out var capStart, ref failure) ||
            !Drop(fillet, otherEnd, TangentRibPoint.OtherEnd, false, out var last, ref failure))
            return false;
        var capLast = default(Point2d);
        if (stop is null && !Drop(end, otherEnd, TangentRibPoint.OtherEnd, true, out capLast, ref failure))
            return false;
        var alongU = Across(start.X, last.X, domain.U);
        if (!alongU && !Across(start.Y, last.Y, domain.V))
            return false;
        var endpoint = otherEnd;
        if (stop is { } station)
        {
            if (!Drop(fillet, station, TangentRibPoint.Stop, false, out var inside, ref failure) ||
                !Drop(end, station, TangentRibPoint.Stop, true, out capLast, ref failure))
                return false;
            var a = alongU ? start.X : start.Y;
            var b = alongU ? last.X : last.Y;
            var s = alongU ? inside.X : inside.Y;
            var resolution = 1e-6 * Math.Max(1, alongU ? domain.Width : domain.Height);
            if (!(s - Math.Min(a, b) > resolution && Math.Max(a, b) - s > resolution))
                return false;
            endpoint = station;
            last = inside;
        }
        var alpha = alongU ? start.Y : start.X;
        if (Math.Abs((alongU ? last.Y : last.X) - alpha) <= 1e-6 * Math.Max(1, Math.Abs(alpha)) ||
            SurfaceParameterCurves.TryReadAffinePatch(fillet, 0) is not { } plane ||
            SurfaceParameterCurves.TryReadAffinePatch(end, 0) is not { } endPlane ||
            plane.Normal.Cross(endPlane.Normal).Length <= 1e-12)
            return false;
        if (reverse)
        {
            (tangentEnd, endpoint) = (endpoint, tangentEnd);
            (start, last) = (last, start);
            (capStart, capLast) = (capLast, capStart);
        }
        var filletTrim = new Line2d(start, last.OffsetFrom(start));
        var endTrim = new Line2d(capStart, capLast.OffsetFrom(capStart));
        if (!LineSegment3d.TryCreate(tangentEnd, endpoint, out var curve) ||
            !new OffsetSurface3d(fillet, 0).TryCertifyLift(filletTrim, curve, new(0, 1), tolerance, out var firstBound) ||
            !new OffsetSurface3d(end, 0).TryCertifyLift(endTrim, curve, new(0, 1), tolerance, out var secondBound))
            return false;
        rib = new(curve, filletTrim, endTrim, Math.Max(firstBound, secondBound));
        return true;

        bool Drop(ISurface3d surface, Point3d point, TangentRibPoint which, bool onEnd, out Point2d uv,
            ref TangentRibDropFailure? refused)
        {
            uv = default;
            if (surface is BSplineSurface spline)
            {
                if (spline.TryDropPoint(point, out var foot))
                {
                    uv = foot.Parameters;
                    return foot.Distance <= tolerance;
                }
            }
            else if (new SurfaceProjector(surface).TryProject(point, out var projected))
            {
                uv = projected.Parameters;
                return projected.Distance <= tolerance;
            }
            refused = new(which, onEnd, tolerance);
            return false;
        }

        static bool Across(double a, double b, ParameterInterval interval)
        {
            var epsilon = 1e-6 * Math.Max(1, interval.Length);
            return Math.Abs(a - interval.Min) <= epsilon && Math.Abs(b - interval.Max) <= epsilon ||
                Math.Abs(a - interval.Max) <= epsilon && Math.Abs(b - interval.Min) <= epsilon;
        }

        static bool TryGetChart(ISurface3d surface, out Bounds2d domain)
        {
            domain = surface switch
            {
                BSplineSurface spline => spline.ActiveSurfaceBounds,
                HomogeneousBSplineSurface spline => new(spline.DomainU.Start, spline.DomainV.Start, spline.DomainU.End, spline.DomainV.End),
                _ => Bounds2d.Empty,
            };
            return domain.IsValid;
        }
    }
}
