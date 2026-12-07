// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Includes the projection corrections in SolidCore geom/global_solver.rs.

namespace TedToolkit.Geometry;

public partial class GlobalSolver<T>
{
    private const double EffectiveZeroSquared = 1e-24;

    /// <summary>Tests whether the branch can still produce an answer under the supplied search rule and objective bound.</summary>
    protected virtual bool BranchMayContainAnswers(
        ReadOnlySpan<SpatialTreeNode<T>> branch, GlobalSearchOptions options, double bestSquared)
    {
        if (branch.Length == 1)
            return true;

        var first = branch[0].Bounds;
        var second = branch[1].Bounds;
        return options.Mode switch
        {
            GlobalSearchMode.Intersect => HasPairwiseOverlap(branch, options.Tolerance),
            GlobalSearchMode.MinimizeDistance => MayImproveMinimum(first, second, options.Tolerance, bestSquared),
            GlobalSearchMode.MaximizeDistance => MayImproveMaximum(first, second, options.Tolerance, bestSquared),
            GlobalSearchMode.AtDistance => MayReachDistance(first, second, options),
            GlobalSearchMode.ProjectedIntersect or GlobalSearchMode.RotatedProjectedIntersect or
                GlobalSearchMode.PerspectiveIntersect or GlobalSearchMode.ProjectedMinimize or GlobalSearchMode.ProjectedMaximize =>
                MayReachProjectedObjective(first, second, options, bestSquared),
            GlobalSearchMode.DirectedMinimize or GlobalSearchMode.DirectedMaximize or GlobalSearchMode.SignedDirectedMinimize =>
                MayReachDirectedObjective(first, second, options, bestSquared),
            GlobalSearchMode.SignedPivotMinimize => MayAlignAroundPivot(first, second, options),
            GlobalSearchMode.RayIntersection => MayIntersectRay(first.Min, second, options, bestSquared),
            GlobalSearchMode.SignedDirectedMinimize3d => MayReachDirectedObjective3d(first, second, options, bestSquared),
            _ => true,
        };
    }

    private static bool HasPairwiseOverlap(ReadOnlySpan<SpatialTreeNode<T>> branch, double tolerance)
    {
        for (var i = 0; i < branch.Length - 1; i++)
        {
            var expanded = branch[i].Bounds.Expand(tolerance);
            for (var j = i + 1; j < branch.Length; j++)
            {
                if (expanded.IsDisjointFrom(branch[j].Bounds))
                    return false;
            }
        }

        return true;
    }

    private static bool MayImproveMinimum(Bounds3d first, Bounds3d second, double tolerance, double bestSquared)
    {
        var distanceSquared = first.MinimumDistanceSquaredTo(second);
        return distanceSquared <= bestSquared || Math.Sqrt(distanceSquared) - tolerance <= Math.Sqrt(bestSquared);
    }

    private static bool MayImproveMaximum(Bounds3d first, Bounds3d second, double tolerance, double bestSquared)
    {
        var distanceSquared = first.MaximumDistanceSquaredTo(second);
        return distanceSquared >= bestSquared || Math.Sqrt(distanceSquared) + tolerance >= Math.Sqrt(bestSquared);
    }

    private static bool MayReachDistance(Bounds3d first, Bounds3d second, GlobalSearchOptions options)
    {
        var targetSquared = options.TargetDistance * options.TargetDistance;
        var target = Math.Sqrt(targetSquared);
        var farthestSquared = first.MaximumDistanceSquaredTo(second);
        if (farthestSquared < targetSquared && Math.Sqrt(farthestSquared) - options.Tolerance < target)
            return false;

        var nearestSquared = first.MinimumDistanceSquaredTo(second);
        return nearestSquared <= targetSquared || Math.Sqrt(nearestSquared) + options.Tolerance <= target;
    }

    private static bool MayReachProjectedObjective(Bounds3d first, Bounds3d second, GlobalSearchOptions options, double bestSquared)
    {
        var (firstCenter, firstRadius, _) = first.GetBoundingSphere();
        var (secondCenter, secondRadius, _) = second.GetBoundingSphere();
        var projection = options.Projection;

        Point3d firstProjected;
        Point3d secondProjected;
        if (options.Mode is GlobalSearchMode.RotatedProjectedIntersect or GlobalSearchMode.PerspectiveIntersect)
        {
            firstProjected = projection.ProjectPointCore(firstCenter);
            secondProjected = projection.ProjectPointCore(secondCenter);
            if (options.Mode == GlobalSearchMode.PerspectiveIntersect)
            {
                firstRadius = PerspectiveRadius(firstCenter, firstRadius, projection);
                secondRadius = PerspectiveRadius(secondCenter, secondRadius, projection);
            }
        }
        else
        {
            firstProjected = firstCenter;
            secondProjected = PlaneProjection3d.ProjectParallelPoint(secondCenter, firstCenter, projection.Axis);
        }

        var separation = Math.Sqrt(secondProjected.OffsetFrom(firstProjected).LengthSquared);
        if (options.Mode is GlobalSearchMode.ProjectedMinimize or GlobalSearchMode.ProjectedMaximize)
        {
            // The projected distance objective is the double cross product with the plane normal.
            // Convert the center distance and radii to those units before adding objective tolerance.
            var scale = projection.Axis.LengthSquared;
            var minimize = options.Mode == GlobalSearchMode.ProjectedMinimize;
            var firstBound = firstRadius * scale + options.Tolerance;
            var secondBound = secondRadius * scale;
            var bound = minimize ? separation * scale - firstBound - secondBound
                : separation * scale + firstBound + secondBound;
            return !double.IsFinite(bound) || (minimize
                ? !(bound > 0 && bound * bound > bestSquared)
                : !(bound * bound < bestSquared));
        }
        return !(separation - (firstRadius + options.Tolerance) - secondRadius > 0);
    }

    private static double PerspectiveRadius(Point3d center, double radius, PlaneProjection3d projection)
    {
        var fromEye = center.OffsetFrom(projection.Auxiliary.AsPoint());
        fromEye.Cross(projection.Axis).TryUnitize(out var first);
        first.Cross(fromEye).TryUnitize(out var second);

        var maximumSquared = 0.0;
        ReadOnlySpan<Vector3d> directions = [first, first.Scale(-1), second, second.Scale(-1)];
        foreach (var direction in directions)
        {
            var squared = projection.ProjectVectorCore(center, direction.Scale(radius)).LengthSquared;
            if (squared > maximumSquared)
                maximumSquared = squared;
        }

        return Math.Sqrt(maximumSquared);
    }

    private static bool MayReachDirectedObjective(Bounds3d first, Bounds3d second, GlobalSearchOptions options, double bestSquared)
    {
        var (firstCenter, firstRadius, _) = first.GetBoundingSphere();
        var (secondCenter, secondRadius, _) = second.GetBoundingSphere();
        var normal = options.Projection.Axis;
        var directedPlaneNormal = options.Direction.Cross(normal);
        var projected = PlaneProjection3d.ProjectParallelPoint(secondCenter, firstCenter, directedPlaneNormal);
        var sumRadius = firstRadius + secondRadius;
        if (projected.OffsetFrom(secondCenter).LengthSquared > sumRadius * sumRadius + 1e-6)
            return false;

        var difference = PlaneProjection3d.ProjectParallelPoint(projected, firstCenter, normal).OffsetFrom(firstCenter);
        var distance = Math.Sqrt(difference.LengthSquared);
        var minimum = distance - firstRadius - secondRadius;
        if (options.Mode == GlobalSearchMode.SignedDirectedMinimize)
        {
            var signedDistance = difference.Dot(options.Direction) < 0 ? -distance : distance;
            var signedMinimum = signedDistance - firstRadius - secondRadius;
            return signedMinimum * Math.Abs(signedMinimum) <= bestSquared;
        }

        var maximum = distance + firstRadius + secondRadius;
        return options.Mode == GlobalSearchMode.DirectedMaximize ? maximum * maximum >= bestSquared
            : minimum <= 0 || minimum * minimum <= bestSquared;
    }

    private static bool MayAlignAroundPivot(Bounds3d first, Bounds3d second, GlobalSearchOptions options)
    {
        var (firstCenter, firstRadius, _) = first.GetBoundingSphere();
        var (secondCenter, secondRadius, _) = second.GetBoundingSphere();
        var normal = options.Projection.Axis;
        var firstOffset = normal.Cross(firstCenter.OffsetFrom(options.Pivot)).Cross(normal);
        var secondOffset = normal.Cross(secondCenter.OffsetFrom(options.Pivot)).Cross(normal);
        var difference = Math.Abs(Math.Sqrt(firstOffset.LengthSquared) - Math.Sqrt(secondOffset.LengthSquared));
        return difference - options.Tolerance <= firstRadius + secondRadius;
    }

    private static bool MayIntersectRay(Point3d origin, Bounds3d box, GlobalSearchOptions options, double bestSquared)
    {
        var (center, radius, _) = box.GetBoundingSphere();
        var line = new Line3d(origin, options.Direction);
        var parameter = line.ClosestParameterTo(center);
        var closest = line.Evaluate(parameter);
        var distance = Math.Sqrt(center.OffsetFrom(closest).LengthSquared);
        if (distance > radius + options.Tolerance || parameter + radius < 0)
            return false;

        var minimum = parameter - radius - options.Tolerance;
        if (minimum > 0 && minimum * minimum > bestSquared)
            return false;

        var length = 2 * (Math.Abs(parameter) + radius);
        var rayBox = new Bounds3d(origin.Along(options.Direction, -length)).Include(origin.Along(options.Direction, length));
        return !rayBox.Expand(options.Tolerance).IsDisjointFrom(box);
    }

    private static bool MayReachDirectedObjective3d(Bounds3d first, Bounds3d second, GlobalSearchOptions options, double bestSquared)
    {
        var (firstCenter, firstRadius, _) = first.GetBoundingSphere();
        var (secondCenter, secondRadius, _) = second.GetBoundingSphere();
        var line = new Line3d(firstCenter, options.Direction);
        var parameter = line.ClosestParameterTo(secondCenter);
        var closest = line.Evaluate(parameter);
        var perpendicular = Math.Sqrt(secondCenter.OffsetFrom(closest).LengthSquared);
        if (perpendicular > firstRadius + secondRadius + options.Tolerance)
            return false;

        var delta = closest.OffsetFrom(firstCenter);
        var distance = Math.Sqrt(delta.LengthSquared);
        if (delta.Dot(options.Direction) < 0)
            distance = -distance;

        var minimum = distance - firstRadius - secondRadius - options.Tolerance;
        return minimum * Math.Abs(minimum) <= bestSquared;
    }

    private static bool IsValidAxis(Vector3d axis) =>
        double.IsFinite(axis.LengthSquared) && axis.LengthSquared >= EffectiveZeroSquared;

    private static void ValidatePruningOptions(GlobalSearchOptions options)
    {
        var mode = options.Mode;
        if (mode == GlobalSearchMode.AtDistance && (!double.IsFinite(options.TargetDistance * options.TargetDistance) || options.TargetDistance < 0))
            throw new ArgumentException("The target distance must be nonnegative with finite square.", nameof(options));

        if (mode is (GlobalSearchMode.RayIntersection or GlobalSearchMode.SignedDirectedMinimize3d) &&
            !double.IsFinite(options.Direction.LengthSquared))
            throw new ArgumentException("The direction must have finite squared length.", nameof(options));

        if (mode is GlobalSearchMode.ProjectedIntersect or GlobalSearchMode.ProjectedMinimize or GlobalSearchMode.ProjectedMaximize
            or GlobalSearchMode.DirectedMinimize or GlobalSearchMode.DirectedMaximize or GlobalSearchMode.SignedDirectedMinimize
            or GlobalSearchMode.SignedPivotMinimize)
        {
            if (options.Projection.Kind != PlaneProjection3d.ProjectionKind.Parallel || !IsValidAxis(options.Projection.Axis))
                throw new ArgumentException("A parallel projection requires a finite, nondegenerate normal.", nameof(options));
        }

        if (mode is (GlobalSearchMode.DirectedMinimize or GlobalSearchMode.DirectedMaximize or GlobalSearchMode.SignedDirectedMinimize) &&
            !IsValidAxis(options.Direction.Cross(options.Projection.Axis)))
            throw new ArgumentException("The directed search requires an axis transverse to its projection normal.", nameof(options));

        if (mode == GlobalSearchMode.RotatedProjectedIntersect &&
            (options.Projection.Kind != PlaneProjection3d.ProjectionKind.Rotation || !IsValidAxis(options.Projection.Axis) ||
             !IsValidAxis(options.Projection.Auxiliary) || !options.Projection.Origin.IsFinite))
            throw new ArgumentException("A rotational projection requires finite nondegenerate axes and an origin.", nameof(options));

        if (mode == GlobalSearchMode.PerspectiveIntersect &&
            (options.Projection.Kind != PlaneProjection3d.ProjectionKind.Perspective || !IsValidAxis(options.Projection.Axis) ||
             !options.Projection.Auxiliary.IsFinite || !options.Projection.Origin.IsFinite))
            throw new ArgumentException("A perspective projection requires a finite nondegenerate normal and finite points.", nameof(options));

        if (mode == GlobalSearchMode.SignedPivotMinimize && !options.Pivot.IsFinite)
            throw new ArgumentException("The pivot must be finite.", nameof(options));
    }
}
