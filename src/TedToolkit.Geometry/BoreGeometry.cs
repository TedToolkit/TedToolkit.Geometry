// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/geom/bore_copies.rs.

namespace TedToolkit.Geometry;

/// <summary>A round bore defined by its axis, radius, and optional blind span.</summary>
/// <param name="Origin">A point on the bore axis.</param>
/// <param name="Axis">The unit bore direction.</param>
/// <param name="Radius">The bore radius.</param>
/// <param name="BlindSpan">The floor and entry points on the axis, or null for a through bore.</param>
public readonly record struct BoreDefinition(Point3d Origin, Vector3d Axis, double Radius, LineSegment3d? BlindSpan = null);

/// <summary>How two bores are related.</summary>
public enum BoreRelation
{
    /// <summary>The bores are distinct and treated as separate holes.</summary>
    Apart,
    /// <summary>The bores share the same hole.</summary>
    Same,
    /// <summary>The bores have distinct parallel axes and form one cut.</summary>
    RunTogether,
}

/// <summary>The direction of a second axis relative to the first within the bore angular tolerance.</summary>
public enum BoreAxisSense
{
    /// <summary>The axes are parallel in opposite directions.</summary>
    Opposite = -1,
    /// <summary>The directions fail the parallel test.</summary>
    NotParallel,
    /// <summary>The axes are parallel in the same direction.</summary>
    Same,
}

/// <summary>Measures a bore axis and classifies the relationship of two bores.</summary>
public static class BoreGeometry
{
    /// <summary>The strict angular tolerance used to compare bore axes, in degrees.</summary>
    public const double ParallelToleranceDegrees = .0256;
    private const double MinimumAxisLengthSquared = 1e-24;

    /// <summary>Determines whether two bores represent one hole, one intersecting cut, or separate holes.</summary>
    /// <param name="first">The reference bore. Its radius scales the axis and blind-span tolerances.</param>
    /// <param name="second">The bore compared with the reference.</param>
    /// <returns>The geometric relation using the first bore's axis as the reference.</returns>
    public static BoreRelation GetRelation(BoreDefinition first, BoreDefinition second)
    {
        if (GetAxisSense(first.Axis, second.Axis) == BoreAxisSense.NotParallel)
            return BoreRelation.Apart;
        var radial = GetRadialDistance(first.Origin, first.Axis, second.Origin);
        var coaxial = radial <= 1e-4 * (1 + first.Radius);
        if (coaxial && first.BlindSpan.HasValue != second.BlindSpan.HasValue)
            return BoreRelation.Apart;
        if (!(coaxial || radial < (first.Radius + second.Radius) * (1 + 1e-6)) || !ShareSpan(first, second))
            return BoreRelation.Apart;
        return coaxial ? BoreRelation.Same : BoreRelation.RunTogether;
    }

    /// <summary>Gets the sense of parallel bore axes, or identifies directions outside the bore tolerance.</summary>
    /// <param name="first">The reference direction.</param>
    /// <param name="second">The direction to compare. Either direction may be scaled.</param>
    /// <returns>The axis sense. A degenerate direction has no parallel sense.</returns>
    public static BoreAxisSense GetAxisSense(Vector3d first, Vector3d second)
    {
        if (first.LengthSquared <= MinimumAxisLengthSquared || second.LengthSquared <= MinimumAxisLengthSquared ||
            !first.TryNormalizeDirection(out var a) || !second.TryNormalizeDirection(out var b))
            return BoreAxisSense.NotParallel;
        var dot = a.Dot(b);
        var acute = Math.Atan2(a.Cross(b).Length, Math.Abs(dot));
        return acute < double.DegreesToRadians(ParallelToleranceDegrees)
            ? dot < 0 ? BoreAxisSense.Opposite : BoreAxisSense.Same
            : BoreAxisSense.NotParallel;
    }

    /// <summary>Gets the signed projection from the origin onto a unit bore direction.</summary>
    /// <remarks>A scaled direction scales the returned projection by the same factor.</remarks>
    public static double GetAxialLevel(Point3d origin, Vector3d axis, Point3d point) => point.OffsetFrom(origin).Dot(axis);

    /// <summary>Gets the distance from a point to the bore's infinite axis.</summary>
    /// <remarks>A degenerate axis is treated as its origin.</remarks>
    public static double GetRadialDistance(Point3d origin, Vector3d axis, Point3d point)
    {
        var squared = axis.LengthSquared;
        var parameter = squared < MinimumAxisLengthSquared ? 0 : point.OffsetFrom(origin).Dot(axis) / squared;
        return Math.Sqrt(origin.Along(axis, parameter).OffsetFrom(point).LengthSquared);
    }

    private static bool ShareSpan(BoreDefinition first, BoreDefinition second)
    {
        if (first.BlindSpan is not { } a || second.BlindSpan is not { } b)
            return true;
        var (a0, a1) = ReadSpan(a);
        var (b0, b1) = ReadSpan(b);
        return Math.Min(a1, b1) - Math.Max(a0, b0) > 1e-6 * (1 + first.Radius);

        (double Min, double Max) ReadSpan(LineSegment3d segment)
        {
            var f = GetAxialLevel(first.Origin, first.Axis, segment.Start);
            var s = GetAxialLevel(first.Origin, first.Axis, segment.End);
            return (Math.Min(f, s), Math.Max(f, s));
        }
    }
}
