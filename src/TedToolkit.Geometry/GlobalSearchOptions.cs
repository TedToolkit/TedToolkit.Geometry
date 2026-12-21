// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmGlobalSolver and SmSolverOperationType, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Specifies the geometric rejection rule and child ordering of a global search.</summary>
public enum GlobalSearchMode
{
    /// <summary>Visits all eligible branches in subdivision order.</summary>
    Find,
    /// <summary>Tests pairwise overlap of the spatial extents within the requested tolerance.</summary>
    Intersect,
    /// <summary>Searches for a minimum Euclidean distance.</summary>
    MinimizeDistance,
    /// <summary>Searches for a maximum Euclidean distance.</summary>
    MaximizeDistance,
    /// <summary>Searches for a particular Euclidean distance.</summary>
    AtDistance,
    /// <summary>Tests for intersections under parallel projection.</summary>
    ProjectedIntersect,
    /// <summary>Tests for intersections under the projection defined by a rotation axis and an in-plane direction.</summary>
    RotatedProjectedIntersect,
    /// <summary>Tests for intersections after projecting the enclosures from a point onto a plane.</summary>
    PerspectiveIntersect,
    /// <summary>Searches for a minimum distance in a projection plane.</summary>
    ProjectedMinimize,
    /// <summary>Searches for a maximum distance in a projection plane.</summary>
    ProjectedMaximize,
    /// <summary>Searches for a minimum unsigned distance along a direction in a projection plane.</summary>
    DirectedMinimize,
    /// <summary>Searches for a maximum unsigned distance along a direction in a projection plane.</summary>
    DirectedMaximize,
    /// <summary>Searches for a minimum signed distance along a direction in a projection plane.</summary>
    SignedDirectedMinimize,
    /// <summary>Searches for compatible radial distances from a pivot in a projection plane.</summary>
    SignedPivotMinimize,
    /// <summary>Searches for an intersection along a ray originating at the minimum corner of the active first-tree node.</summary>
    RayIntersection,
    /// <summary>Searches for a minimum signed distance along a direction in three dimensions.</summary>
    SignedDirectedMinimize3d,
    /// <summary>Uses the signed 3D maximization objective with default branch eligibility.</summary>
    SignedDirectedMaximize3d,
    /// <summary>Uses the signed angular minimization objective with default branch eligibility.</summary>
    SignedAngleMinimize,
}

/// <summary>Configures one traversal of a spatial hierarchy or a product of hierarchies.</summary>
/// <param name="Mode">The applicable geometric rejection and ordering rules.</param>
/// <param name="Tolerance">The nonnegative spatial tolerance.</param>
/// <param name="InitialBestSquared">The best objective bound known before traversal, optionally signed for directed searches.</param>
/// <param name="TargetDistance">The nonnegative target for <see cref="GlobalSearchMode.AtDistance"/>.</param>
/// <param name="Projection">The geometric projection used by projected, planar directed, and pivot searches.</param>
/// <param name="Direction">The ray or search direction for ray and directed searches.</param>
/// <param name="Pivot">The pivot point for a pivot search.</param>
public readonly record struct GlobalSearchOptions(
    GlobalSearchMode Mode = GlobalSearchMode.Find,
    double Tolerance = 0,
    double? InitialBestSquared = null,
    double TargetDistance = 0,
    PlaneProjection3d Projection = default,
    Vector3d Direction = default,
    Point3d Pivot = default)
{
    internal const double UnresolvedObjective = 1e20;

    internal double StartingBound
    {
        get
        {
            var initial = InitialBestSquared ?? UnresolvedObjective;
            return initial == UnresolvedObjective && Mode is (GlobalSearchMode.MaximizeDistance or
                GlobalSearchMode.DirectedMaximize or GlobalSearchMode.ProjectedMaximize)
                ? 0 : initial;
        }
    }

    internal bool HasValidObjectiveSettings =>
        Enum.IsDefined(Mode) && Tolerance >= 0 && double.IsFinite(Tolerance) &&
        (InitialBestSquared is not { } bound || IsValidBound(bound));

    internal bool IsValidBound(double value) => double.IsFinite(value) && (value >= 0 || IsSignedObjective(Mode));

    internal static bool IsSignedObjective(GlobalSearchMode mode) =>
        mode is GlobalSearchMode.SignedDirectedMinimize or GlobalSearchMode.SignedPivotMinimize or
            GlobalSearchMode.SignedDirectedMinimize3d or GlobalSearchMode.SignedDirectedMaximize3d or GlobalSearchMode.SignedAngleMinimize;
}

/// <summary>The outcome of a local solve attempt during traversal.</summary>
/// <param name="NeedsSubdivision">Whether to continue into the children of the current branch.</param>
/// <param name="BestSquared">A replacement objective bound for the remaining traversal, or null to keep the current bound.</param>
public readonly record struct GlobalLocalSolveResult(bool NeedsSubdivision, double? BestSquared = null);
