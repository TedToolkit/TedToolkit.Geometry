// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from the classification routines in SmExtent2d.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>The coordinate edges of a two-dimensional domain.</summary>
[Flags]
public enum Bounds2dEdges
{
    /// <summary>No edge.</summary>
    None = 0,
    /// <summary>The first coordinate's minimum.</summary>
    UMinimum = 1,
    /// <summary>The second coordinate's minimum.</summary>
    VMinimum = 2,
    /// <summary>The first coordinate's maximum.</summary>
    UMaximum = 4,
    /// <summary>The second coordinate's maximum.</summary>
    VMaximum = 8,
}

/// <summary>Classifies the direction associated with a domain point.</summary>
public enum Bounds2dDirection
{
    /// <summary>The coordinate classifications did not select a case.</summary>
    Unexpected,
    /// <summary>The value has not been classified.</summary>
    Uninitialized,
    /// <summary>A degenerate domain has no applicable direction.</summary>
    None,
    /// <summary>The direction points toward the interior.</summary>
    Inward,
    /// <summary>The direction points toward the exterior.</summary>
    Outward,
    /// <summary>The direction follows the first axis in its positive sense.</summary>
    TangentPositiveU,
    /// <summary>The direction follows the second axis in its positive sense.</summary>
    TangentPositiveV,
    /// <summary>The direction follows the first axis in its negative sense.</summary>
    TangentNegativeU,
    /// <summary>The direction follows the second axis in its negative sense.</summary>
    TangentNegativeV,
}

public readonly partial record struct Bounds2d
{
    /// <summary>Classifies the point independently along each coordinate using the supplied tolerances.</summary>
    public (IntervalPointLocation U, IntervalPointLocation V) Classify(
        Point2d point, double uTolerance = EffectiveZero, double? vTolerance = null) =>
        (_u.Classify(point.X, uTolerance), _v.Classify(point.Y, vTolerance ?? uTolerance));

    /// <summary>Returns the axis classifications and the SMLib direction classification at the point.</summary>
    /// <remarks>The pinned routine derives the angle from the point coordinates and ignores <paramref name="direction"/>.</remarks>
    public (IntervalPointLocation U, IntervalPointLocation V, Bounds2dDirection Direction) ClassifyDirection(
        Point2d point, Vector2d direction, double uTolerance = EffectiveZero, double? vTolerance = null)
    {
        var (u, v) = Classify(point, uTolerance, vTolerance);
        if (u == IntervalPointLocation.Outside || v == IntervalPointLocation.Outside)
            return (u, v, Bounds2dDirection.Outward);
        if (u == IntervalPointLocation.Inside && v == IntervalPointLocation.Inside)
            return (u, v, Bounds2dDirection.Inward);
        if (u == IntervalPointLocation.Both || v == IntervalPointLocation.Both)
            return (u, v, Bounds2dDirection.None);

        var angle = AngleFromPointToPositiveU(point);
        var halfPi = Math.PI / 2;
        var threeHalfPi = 3 * halfPi;
        const double angleTolerance = 0.5 * Math.PI / 180;
        var tangent =
            angle < angleTolerance || Math.Abs(Math.Tau - angle) < angleTolerance ? Bounds2dEdges.UMinimum :
            Math.Abs(halfPi - angle) < angleTolerance ? Bounds2dEdges.VMinimum :
            Math.Abs(Math.PI - angle) < angleTolerance ? Bounds2dEdges.UMaximum :
            Math.Abs(threeHalfPi - angle) < angleTolerance ? Bounds2dEdges.VMaximum :
            Bounds2dEdges.None;

        var (tangents, inward) = (u, v) switch
        {
            (IntervalPointLocation.Start, IntervalPointLocation.Start) =>
                (Bounds2dEdges.UMinimum | Bounds2dEdges.VMinimum, angle < halfPi),
            (IntervalPointLocation.Start, IntervalPointLocation.End) =>
                (Bounds2dEdges.UMinimum | Bounds2dEdges.VMaximum, angle > threeHalfPi),
            (IntervalPointLocation.End, IntervalPointLocation.Start) =>
                (Bounds2dEdges.UMaximum | Bounds2dEdges.VMinimum, angle > halfPi && angle < Math.PI),
            (IntervalPointLocation.End, IntervalPointLocation.End) =>
                (Bounds2dEdges.UMaximum | Bounds2dEdges.VMaximum, angle > Math.PI && angle < threeHalfPi),
            (IntervalPointLocation.Start, IntervalPointLocation.Inside) =>
                (Bounds2dEdges.VMinimum | Bounds2dEdges.VMaximum, angle < halfPi || angle > threeHalfPi),
            (IntervalPointLocation.Inside, IntervalPointLocation.Start) =>
                (Bounds2dEdges.UMinimum | Bounds2dEdges.UMaximum, angle < Math.PI),
            (IntervalPointLocation.Inside, IntervalPointLocation.End) =>
                (Bounds2dEdges.UMinimum | Bounds2dEdges.UMaximum, angle > Math.PI),
            // The upper-U edge uses the native disjunctive angle test.
            (IntervalPointLocation.End, IntervalPointLocation.Inside) =>
                (Bounds2dEdges.VMinimum | Bounds2dEdges.VMaximum, angle > halfPi || angle < threeHalfPi),
            _ => (Bounds2dEdges.None, false),
        };
        var classification = (tangents & tangent) switch
        {
            Bounds2dEdges.UMinimum => Bounds2dDirection.TangentPositiveU,
            Bounds2dEdges.VMinimum => Bounds2dDirection.TangentPositiveV,
            Bounds2dEdges.UMaximum => Bounds2dDirection.TangentNegativeU,
            Bounds2dEdges.VMaximum => Bounds2dDirection.TangentNegativeV,
            _ when tangents == Bounds2dEdges.None => Bounds2dDirection.Unexpected,
            _ => inward ? Bounds2dDirection.Inward : Bounds2dDirection.Outward,
        };
        return (u, v, classification);
    }

    /// <summary>Checks whether opposite endpoints meet along both axes, using the native tolerance floor.</summary>
    public bool TouchesAtCorner(Bounds2d other, double tolerance = 0)
    {
        tolerance = Math.Max(tolerance, EffectiveZero * Math.Min(Math.Sqrt(Size.LengthSquared), Math.Sqrt(other.Size.LengthSquared)));
        return OppositeEndpointsMeet(_u, other._u, tolerance) && OppositeEndpointsMeet(_v, other._v, tolerance);
    }

    /// <summary>Whether the point is within tolerance of a side of the extent over its coordinate span.</summary>
    public bool IsOnBoundary(Point2d point, double tolerance = EffectiveZero) =>
        TryGetBoundaryInwardVector(point, out _, tolerance);

    /// <summary>
    /// Checks the extent's sides within tolerance and reports signed inward components.
    /// A matching side requires the other coordinate to lie within its span expanded by the tolerance.
    /// When both edges match on an axis, its minimum edge takes precedence.
    /// </summary>
    /// <remarks>The inward vector is zero when no side matches.</remarks>
    public bool TryGetBoundaryInwardVector(Point2d point, out Vector2d inward, double tolerance = EffectiveZero)
    {
        // SolidCore geom/extent2d.rs::Extent2d::is_point_on_boundary (SCX catalogue 152).
        var xIn = point.X >= _u.Min - tolerance && point.X <= _u.Max + tolerance;
        var yIn = point.Y >= _v.Min - tolerance && point.Y <= _v.Max + tolerance;
        var u = 0d;
        var v = 0d;
        if (yIn && Math.Abs(point.X - _u.Min) <= tolerance)
            u = 1;
        else if (yIn && Math.Abs(point.X - _u.Max) <= tolerance)
            u = -1;
        if (xIn && Math.Abs(point.Y - _v.Min) <= tolerance)
            v = 1;
        else if (xIn && Math.Abs(point.Y - _v.Max) <= tolerance)
            v = -1;

        inward = new(u, v);
        return u != 0 || v != 0;
    }

    /// <summary>Returns the flags for all supporting edge lines within tolerance of the point.</summary>
    /// <remarks>Each coordinate is checked independently, including outside the side's span.</remarks>
    public Bounds2dEdges GetBoundaryEdges(Point2d point, double tolerance = EffectiveZero)
    {
        var edges = Bounds2dEdges.None;
        if (Math.Abs(point.X - _u.Min) <= tolerance)
            edges |= Bounds2dEdges.UMinimum;
        if (Math.Abs(point.Y - _v.Min) <= tolerance)
            edges |= Bounds2dEdges.VMinimum;
        if (Math.Abs(point.X - _u.Max) <= tolerance)
            edges |= Bounds2dEdges.UMaximum;
        if (Math.Abs(point.Y - _v.Max) <= tolerance)
            edges |= Bounds2dEdges.VMaximum;
        return edges;
    }

    /// <summary>Returns the sector in degrees assigned by SMLib to a contained point on an edge or corner.</summary>
    /// <remarks>The pinned routine returns an empty interval for interior points and ambiguous edge combinations.</remarks>
    public ParameterInterval GetInteriorSectorDegrees(Point2d point, double tolerance = 1.2e-8)
    {
        if (!Contains(point, tolerance))
            return ParameterInterval.Empty;

        return GetBoundaryEdges(point, tolerance) switch
        {
            Bounds2dEdges.UMinimum | Bounds2dEdges.VMinimum => new(0, 90),
            Bounds2dEdges.VMinimum | Bounds2dEdges.UMaximum => new(90, 180),
            Bounds2dEdges.UMaximum | Bounds2dEdges.VMaximum => new(180, 270),
            Bounds2dEdges.VMaximum | Bounds2dEdges.UMinimum => new(270, 360),
            Bounds2dEdges.UMinimum => new(-90, 90),
            Bounds2dEdges.VMinimum => new(0, 180),
            Bounds2dEdges.UMaximum => new(90, 270),
            Bounds2dEdges.VMaximum => new(180, 360),
            _ => ParameterInterval.Empty,
        };
    }

    private static bool OppositeEndpointsMeet(ParameterInterval first, ParameterInterval second, double tolerance) =>
        Math.Abs(first.Min - second.Max) < tolerance || Math.Abs(first.Max - second.Min) < tolerance;

    private static double AngleFromPointToPositiveU(Point2d point)
    {
        var squaredLength = point.X * point.X + point.Y * point.Y;
        if (squaredLength <= EffectiveZero * EffectiveZero)
            return 0;

        var squaredDot = point.X * point.X / squaredLength;
        var dot = Math.CopySign(Math.Sqrt(squaredDot), point.X);
        var cross = -point.Y;
        var angle = squaredDot < 0.81 ? Math.Acos(dot) : Math.Asin(Math.Sqrt(cross * cross / squaredLength));
        if (squaredDot >= 0.81 && dot < 0)
            angle = Math.PI - angle;
        var scaledZero = EffectiveZero * (1 + Math.Max(1, Math.Max(Math.Abs(point.X), Math.Abs(point.Y))));
        if (cross < -2 * scaledZero)
            return Math.Tau - angle;
        if (cross < 0)
            return Math.Abs(angle) < 0.1 ? 0 : Math.PI;
        return angle;
    }
}
