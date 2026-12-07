// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts both smgu_IsDogLeg overloads in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Shape predicates for ordered polyline vertices.</summary>
public static class PolylineGeometry
{
    /// <summary>Tests whether a spatial four-point chain has two bends and a large transverse offset.</summary>
    /// <param name="first">The start vertex.</param>
    /// <param name="second">The vertex at the first bend.</param>
    /// <param name="third">The vertex at the second bend.</param>
    /// <param name="fourth">The end vertex.</param>
    /// <param name="bendToleranceRadians">The strict angular tolerance from a right-angle bend.</param>
    /// <param name="parallelToleranceRadians">The strict angle tolerance between the middle edge and the endpoint chord lines.</param>
    /// <returns>True when both bend tests and the middle-edge alignment test pass.</returns>
    public static bool IsDogLeg(Point3d first, Point3d second, Point3d third, Point3d fourth,
        double bendToleranceRadians = 35 * Math.PI / 180, double parallelToleranceRadians = Math.PI / 4) =>
        IsDogLegCore(first, second, third, fourth, bendToleranceRadians, parallelToleranceRadians, checkOuterHeading: false);

    /// <summary>Tests whether a planar four-point chain has two bends and a large transverse offset.</summary>
    /// <remarks>The planar form also compares the directed first and last edge headings.</remarks>
    public static bool IsDogLeg(Point2d first, Point2d second, Point2d third, Point2d fourth,
        double bendToleranceRadians = 35 * Math.PI / 180, double parallelToleranceRadians = Math.PI / 4) =>
        IsDogLegCore(new(first.X, first.Y, 0), new(second.X, second.Y, 0), new(third.X, third.Y, 0),
            new(fourth.X, fourth.Y, 0), bendToleranceRadians, parallelToleranceRadians, checkOuterHeading: true);

    private static bool IsDogLegCore(Point3d first, Point3d second, Point3d third, Point3d fourth,
        double bendTolerance, double parallelTolerance, bool checkOuterHeading)
    {
        if (!double.IsFinite(bendTolerance) || !double.IsFinite(parallelTolerance) || bendTolerance < 0 || parallelTolerance < 0 ||
            !second.OffsetFrom(first).TryNormalizeDirection(out var start) ||
            !third.OffsetFrom(second).TryNormalizeDirection(out var middle) ||
            !fourth.OffsetFrom(third).TryNormalizeDirection(out var end) ||
            !fourth.OffsetFrom(first).TryNormalizeDirection(out var chord))
            return false;

        return Math.Atan2(Math.Abs(start.Dot(middle)), start.Cross(middle).Length) < bendTolerance &&
            Math.Atan2(Math.Abs(end.Dot(middle)), end.Cross(middle).Length) < bendTolerance &&
            Math.Atan2(chord.Cross(middle).Length, Math.Abs(chord.Dot(middle))) < parallelTolerance &&
            (!checkOuterHeading || Math.Atan2(start.Cross(end).Length, start.Dot(end)) < parallelTolerance);
    }
}
