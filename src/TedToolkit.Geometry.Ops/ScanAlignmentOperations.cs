// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's solidcore-ops/src/scan_align.rs.

namespace TedToolkit.Geometry.Ops;

/// <summary>The datum geometry and rigid placement calculated for scan alignment.</summary>
/// <param name="PlaneFit">The fitted or explicitly supplied primary datum.</param>
/// <param name="Origin">The raw origin and its projection onto the primary plane.</param>
/// <param name="Source">The datum frame built on the primary plane.</param>
/// <param name="Target">The requested target frame.</param>
/// <param name="Alignment">The proper rigid placement and its rotation diagnostics.</param>
public readonly record struct ScanAlignmentResult(ScanPlaneFit3d PlaneFit, ScanOriginProjection3d Origin,
    Frame3d Source, Frame3d Target, ScanRigidAlignment3d Alignment);

/// <summary>Aligns scan geometry using a primary plane, a secondary direction, and an origin.</summary>
public static class ScanAlignmentOperations
{
    /// <summary>Aligns primary and secondary datums to a target frame.</summary>
    /// <param name="planeFit">A fitted or validated primary plane from <see cref="ScanDatum3d"/>.</param>
    /// <param name="direction">A finite direction that has a component along the primary plane.</param>
    /// <param name="rawOrigin">The finite point used to locate the datum origin.</param>
    /// <param name="target">The target frame.</param>
    /// <param name="result">The source and target datums and the rigid placement on success.</param>
    /// <param name="flipNormal">Whether to reverse the plane normal in the source frame.</param>
    /// <param name="flipDirection">Whether to reverse the in-plane direction in the source frame.</param>
    public static bool TryAlign(ScanPlaneFit3d planeFit, Vector3d direction, Point3d rawOrigin, Frame3d target,
        out ScanAlignmentResult result, bool flipNormal = false, bool flipDirection = false)
    {
        result = default;
        if (!ScanDatum3d.TryBuildFrame(planeFit.Plane, direction, rawOrigin, out var source, out var projection,
                flipNormal, flipDirection) || !ScanDatum3d.TryAlignFrames(source, target, out var alignment))
            return false;
        result = new(planeFit, projection, source, target, alignment);
        return true;
    }

    /// <summary>Aligns datums using two measured points to define the secondary direction.</summary>
    /// <param name="planeFit">A fitted or validated primary plane from <see cref="ScanDatum3d"/>.</param>
    /// <param name="from">The first direction point.</param>
    /// <param name="to">The second direction point.</param>
    /// <param name="rawOrigin">The finite point used to locate the datum origin.</param>
    /// <param name="target">The target frame.</param>
    /// <param name="result">The source and target datums and the rigid placement on success.</param>
    /// <param name="tolerance">The finite positive threshold for the measured and in-plane distances.</param>
    /// <param name="flipNormal">Whether to reverse the plane normal in the source frame.</param>
    /// <param name="flipDirection">Whether to reverse the in-plane direction in the source frame.</param>
    public static bool TryAlign(ScanPlaneFit3d planeFit, Point3d from, Point3d to, Point3d rawOrigin, Frame3d target,
        out ScanAlignmentResult result, double tolerance = 1e-6, bool flipNormal = false, bool flipDirection = false)
    {
        result = default;
        return ScanDatum3d.TryProjectDirection(from, to, planeFit.Plane.Normal, tolerance, out var direction) &&
            TryAlign(planeFit, direction, rawOrigin, target, out result, flipNormal, flipDirection);
    }
}
