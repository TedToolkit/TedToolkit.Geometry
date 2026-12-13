// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend/fillet_solver/p5/recovery.rs::tangent and error/blend/crossing.rs.

namespace TedToolkit.Geometry;

/// <summary>The missing input of the side-edge projection used to evaluate a rail crossing.</summary>
public enum BrepRolloverCrossingInput
{
    /// <summary>The target side edge has no spatial curve.</summary>
    SideEdgeCurve,
    /// <summary>The bounded minimum-distance query found no parameter on the curve.</summary>
    CrossingOnSideEdge,
}

/// <summary>The location and two-face tangency classification of a rail's projected crossing.</summary>
public readonly record struct BrepRolloverCrossingTangency(double Parameter, bool IsTangent, bool OppositeNormals);

public sealed partial class Brep
{
    /// <summary>Drops the crossing onto the modeled side-edge interval, then judges tangency at the resolved parameter.</summary>
    /// <remarks>The query uses the closest foot at any distance. A successfully evaluated sharp event returns true with
    /// <see cref="BrepRolloverCrossingTangency.IsTangent"/> false. The two adjacent faces need evaluable boundary frames.</remarks>
    public bool TryGetRolloverCrossingTangency(BrepEdgeId sideEdge, Point3d crossing, double tangencyToleranceRadians,
        out BrepRolloverCrossingTangency judgement, out BrepRolloverCrossingInput? missing)
    {
        var edge = RequireEdgeForQuery(sideEdge);
        ValidateSectorAngle(tangencyToleranceRadians);
        judgement = default;
        missing = null;
        if (edge.Curve is null)
        {
            missing = BrepRolloverCrossingInput.SideEdgeCurve;
            return false;
        }
        if (ClosestPointOnEdge(sideEdge, crossing, 1e-6) is not { EdgeParameter: { } t })
        {
            missing = BrepRolloverCrossingInput.CrossingOnSideEdge;
            return false;
        }
        if (!TryMeasureCliffTangencyAt(sideEdge, t, tangencyToleranceRadians, out var tangent, out var opposite))
            return false;
        judgement = new(t, tangent, opposite);
        return true;
    }
}
