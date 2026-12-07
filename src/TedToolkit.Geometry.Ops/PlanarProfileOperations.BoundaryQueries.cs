// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/{line_split,footprint,board_drill}.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Ops;

public static partial class PlanarProfileOperations
{
    /// <inheritdoc cref="PlanarBoundaryQueries.GetSplitParameters"/>
    public static ImmutableArray<double> GetSplitParameters(Point2d start, Point2d end, ReadOnlySpan<Point2d> points, double tolerance) =>
        PlanarBoundaryQueries.GetSplitParameters(start, end, points, tolerance);

    /// <inheritdoc cref="PlanarBoundaryQueries.PathRunsInside"/>
    public static bool PathRunsInside(ReadOnlySpan<Point2d> path, ReadOnlySpan<PolygonFootprint2d> regions, double margin) =>
        PlanarBoundaryQueries.PathRunsInside(path, regions, margin);

    /// <inheritdoc cref="DrilledOpening2d.GetDirectionAngle"/>
    public static double GetDrillDirectionAngle(Point2d from, Point2d to) => DrilledOpening2d.GetDirectionAngle(from, to);

    /// <summary>Determines whether a circular or slotted opening meets any of the closed outlines.</summary>
    public static bool DrillReachesOutlines(DrilledOpening2d opening, ReadOnlySpan<ImmutableArray<Point2d>> loops) =>
        opening.ReachesOutlines(loops);

    /// <summary>Checks all sampled points of a side against an opening's wall and chord allowance.</summary>
    public static bool IsSideOnDrillWall(DrilledOpening2d opening, ReadOnlySpan<Point2d> points, double chordSag) =>
        opening.IsSideOnWall(points, chordSag);
}
