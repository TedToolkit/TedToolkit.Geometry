// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts signed offset construction and analytic plane pairs in surface/plane/p2.rs.

namespace TedToolkit.Geometry;

/// <summary>Classifies the common geometry of two affine planes and their optional trim rectangles.</summary>
public enum PlanarSurfaceSectionKind
{
    /// <summary>The supports or their active domains are separated.</summary>
    Disjoint,

    /// <summary>The common line is unbounded or has a positive-length interval.</summary>
    Crossing,

    /// <summary>The active domains meet in one point or a segment shorter than tolerance.</summary>
    Touching,

    /// <summary>The supports coincide within tolerance and their projected active domains meet.</summary>
    Coincident,
}

/// <summary>The analytic section of two affine planes.</summary>
/// <param name="Kind">The contact classification.</param>
/// <param name="Line">The oriented line for crossing and touching results, if present.</param>
/// <param name="LineParameters">The finite interval on the line, or null for an unbounded crossing.</param>
public readonly record struct PlanarSurfaceSection(PlanarSurfaceSectionKind Kind, Line3d? Line = null,
    ParameterInterval? LineParameters = null);

public sealed partial class PlanarSurface3d
{
    /// <summary>Copies the plane after translation along its oriented unit normal.</summary>
    /// <param name="signedDistance">A finite signed distance in model units.</param>
    /// <returns>A plane with the same U and V displacement vectors.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The distance is nonfinite.</exception>
    /// <exception cref="ArithmeticException">The offset origin exceeds double precision.</exception>
    public PlanarSurface3d OffsetBy(double signedDistance)
    {
        if (!double.IsFinite(signedDistance))
            throw new ArgumentOutOfRangeException(nameof(signedDistance));
        var normal = Normal;
        var origin = Origin.Along(normal, signedDistance);
        if (!origin.IsFinite)
            throw new ArithmeticException("The offset origin exceeds double precision.");
        if (DefiningPoints is { } points)
        {
            var u = points.U.Along(normal, signedDistance);
            var v = points.V.Along(normal, signedDistance);
            if (u.OffsetFrom(origin) == AxisU && v.OffsetFrom(origin) == AxisV)
                return FromPoints(origin, u, v);
        }
        return new(origin, AxisU, AxisV);
    }

    /// <summary>Finds the common line or coincident support of two optionally bounded planes.</summary>
    /// <param name="other">The second plane.</param>
    /// <param name="domain">The first plane's finite active rectangle, or null for the infinite plane.</param>
    /// <param name="otherDomain">The second plane's finite active rectangle, or null for the infinite plane.</param>
    /// <param name="distanceTolerance">The finite nonnegative distance for coplanarity and short contacts.</param>
    /// <returns>A crossing line, a touching point, a coincidence classification, or a disjoint result.</returns>
    /// <remarks>The line direction is the ordered cross product of the two normals.
    /// Bounded line intervals are in model distance units along that unit direction.</remarks>
    /// <exception cref="ArgumentNullException">The second plane is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A domain or the tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The intersection or a projected parameter exceeds the finite range.</exception>
    public PlanarSurfaceSection IntersectPlane(PlanarSurface3d other, Bounds2d? domain = null,
        Bounds2d? otherDomain = null, double distanceTolerance = 1e-8)
    {
        ArgumentNullException.ThrowIfNull(other);
        ValidateDistance(distanceTolerance, nameof(distanceTolerance));
        if (domain is { } firstBounds)
            ValidateRectangle(firstBounds, nameof(domain));
        if (otherDomain is { } secondBounds)
            ValidateRectangle(secondBounds, nameof(otherDomain));

        var first = new Plane3d(MidpointOf(domain), Normal);
        var second = new Plane3d(other.MidpointOf(otherDomain), other.Normal);
        var cross = first.Normal.Cross(second.Normal);
        if (cross.Length < 1e-8)
        {
            var offset = ScaledPosition(second.Origin).Subtract(ScaledPosition(first.Origin));
            var separation = Math.Abs(offset.Dot(ScaledVector3d.From(first.Normal)).ToDouble());
            if (separation > distanceTolerance || domain is { } rectangle && otherDomain is { } otherRectangle &&
                !ProjectedRectanglesMeet(rectangle, other, otherRectangle))
                return default;
            return new(PlanarSurfaceSectionKind.Coincident);
        }

        var direction = cross.Divide(cross.Length);
        var anchor = domain.HasValue == otherDomain.HasValue ? first.Origin.Midpoint(second.Origin)
            : domain.HasValue ? first.Origin : second.Origin;
        if (!first.TryIntersect(second, new(anchor, direction), out var origin))
            throw new ArithmeticException("The plane intersection line exceeds double precision.");
        var line = new Line3d(origin, direction);
        if (domain is null && otherDomain is null)
            return new(PlanarSurfaceSectionKind.Crossing, line);

        var interval = new ParameterInterval(double.NegativeInfinity, double.PositiveInfinity);
        if (domain is { } bounds &&
            (!TryClipLine(line, bounds, out var a) || !interval.TryIntersect(a, out interval)))
            return default;
        if (otherDomain is { } otherBounds &&
            (!other.TryClipLine(line, otherBounds, out var b) || !interval.TryIntersect(b, out interval)))
            return default;
        if (interval.Length == 0 || interval.Length < distanceTolerance)
            return new(PlanarSurfaceSectionKind.Touching, line, new(interval.Min));
        return new(PlanarSurfaceSectionKind.Crossing, line, interval);
    }

    private Point3d MidpointOf(Bounds2d? domain) => domain is { } bounds
        ? Evaluate(double.Lerp(bounds.Min.X, bounds.Max.X, .5), double.Lerp(bounds.Min.Y, bounds.Max.Y, .5))
        : Origin;

    private bool ProjectedRectanglesMeet(Bounds2d domain, PlanarSurface3d other, Bounds2d otherDomain)
    {
        var lo = domain.Min;
        var hi = domain.Max;
        var from = otherDomain.Min;
        var to = otherDomain.Max;
        Span<Point2d> first = [lo, new(hi.X, lo.Y), new(lo.X, hi.Y), hi];
        Span<Point2d> second =
        [
            GetParameters(other.Evaluate(from.X, from.Y)), GetParameters(other.Evaluate(to.X, from.Y)),
            GetParameters(other.Evaluate(from.X, to.Y)), GetParameters(other.Evaluate(to.X, to.Y)),
        ];
        var u = second[1].OffsetFrom(second[0]);
        var v = second[2].OffsetFrom(second[0]);
        return !Separates(first, second, new(1, 0)) && !Separates(first, second, new(0, 1)) &&
            !Separates(first, second, new(-u.Y, u.X)) && !Separates(first, second, new(-v.Y, v.X));
    }

    private static bool Separates(ReadOnlySpan<Point2d> first, ReadOnlySpan<Point2d> second, Vector2d axis)
    {
        var size = axis.MaximumMagnitude;
        if (size == 0)
            return false;
        axis = new(axis.X / size, axis.Y / size);
        var origin = first[0];
        var a = Project(first, origin, axis);
        var b = Project(second, origin, axis);
        return a.IsDisjointFrom(b);

        static ParameterInterval Project(ReadOnlySpan<Point2d> points, Point2d origin, Vector2d axis)
        {
            var range = ParameterInterval.Empty;
            foreach (var point in points)
                range = range.Include(point.OffsetFrom(origin).Dot(axis));
            return range;
        }
    }
}
