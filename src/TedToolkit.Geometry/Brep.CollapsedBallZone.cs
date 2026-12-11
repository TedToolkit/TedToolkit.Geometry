// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts fillet_exact.rs::ball_zone_state and the input failures in error/blend/input.rs.

namespace TedToolkit.Geometry;

/// <summary>An unavailable topology input for a constant-ball solver.</summary>
public abstract record BrepMissingBlendInput
{
    private BrepMissingBlendInput() { }

    /// <summary>The solver has no edge use on the indexed rail.</summary>
    public sealed record SolverEdgeUse(int Rail) : BrepMissingBlendInput;

    /// <summary>The identified occurrence has no spatial edge.</summary>
    public sealed record EdgeUseEdge(BrepEdgeUseReference Use) : BrepMissingBlendInput;

    /// <summary>The spatial edge has no evaluation curve.</summary>
    public sealed record EdgeCurve(BrepEdgeId Edge) : BrepMissingBlendInput;
}

/// <summary>The collapsed-offset classification of an edge under a constant rolling ball.</summary>
public abstract record BrepCollapsedBallZone
{
    private BrepCollapsedBallZone() { }
    /// <summary>The edge closes on itself or neither support offset collapses.</summary>
    public sealed record Unclassified : BrepCollapsedBallZone;
    /// <summary>A support collapses and the ball's zone is open at an end.</summary>
    /// <param name="FaceRadius">The radius of the collapsed support in model units.</param>
    public sealed record Open(double FaceRadius) : BrepCollapsedBallZone;
}

public sealed partial class Brep
{
    /// <summary>Classifies the constant-ball zone from the solver's first rail occurrence.</summary>
    /// <param name="firstRail">The occurrence on rail zero, or null when the solver has no occurrence.</param>
    /// <param name="radius">The finite positive radius in model units. The rolling ball is on the material side of the round.</param>
    /// <param name="zone">The classified result on success.</param>
    /// <param name="missing">The first required topology input that is absent, when applicable.</param>
    /// <param name="cancellationToken">Cancels geometric verification.</param>
    /// <remarks>Handles closed guides, two planar supports, and a proved cylinder/spherical-pocket tangent end.
    /// Returns false when an open edge requires another end or offset analysis.</remarks>
    public bool TryClassifyCollapsedBallZone(BrepEdgeUseReference? firstRail, double radius,
        out BrepCollapsedBallZone? zone, out BrepMissingBlendInput? missing, CancellationToken cancellationToken = default)
    {
        if (!(radius > 0 && double.IsFinite(radius))) throw new ArgumentOutOfRangeException(nameof(radius));
        cancellationToken.ThrowIfCancellationRequested();
        zone = null;
        missing = null;
        if (firstRail is not { } use)
        {
            missing = new BrepMissingBlendInput.SolverEdgeUse(0);
            return false;
        }
        var face = RequireFaceForQuery(use.Face);
        if ((uint)use.LoopIndex >= face.Loops.Length) throw new ArgumentOutOfRangeException(nameof(firstRail));
        var loop = GetLoop(face.Loops[use.LoopIndex]);
        if ((uint)use.TrimIndex >= loop.TrimCount) throw new ArgumentOutOfRangeException(nameof(firstRail));
        var trim = loop.GetTrim(use.TrimIndex);
        if (trim.IsReversed != use.IsUpper) throw new ArgumentException("The occurrence side does not match its trim.", nameof(firstRail));
        if (trim.Edge is not { } edgeId)
        {
            missing = new BrepMissingBlendInput.EdgeUseEdge(use);
            return false;
        }
        var edge = GetEdge(edgeId);
        if (edge.StartVertex == edge.EndVertex)
        {
            zone = new BrepCollapsedBallZone.Unclassified();
            return true;
        }
        if (edge.Curve is null)
        {
            missing = new BrepMissingBlendInput.EdgeCurve(edgeId);
            return false;
        }
        if (GetRadialEdgeUses(edgeId) is not [var first, var second] || first.Face == second.Face) return false;
        if (ReadJoinPlane(GetFace(first.Face)) is not null && ReadJoinPlane(GetFace(second.Face)) is not null)
        {
            zone = new BrepCollapsedBallZone.Unclassified();
            return true;
        }
        // The complete edge and both end planes are certified by the tangent-cylinder fit.
        // At this inward R=wall radius the axis is the collapsed offset; the spherical
        // pocket's offset remains a sphere. Every ball center lies beyond the proved end.
        if (!TryReadPastCylinderRoundEnd(new(edgeId, radius), cancellationToken, out var end)) return false;
        var cylinder = GetFace(first.Face).SurfaceLabel as CylinderFaceLabel ?? GetFace(second.Face).SurfaceLabel as CylinderFaceLabel;
        var sphere = GetFace(first.Face).SurfaceLabel as SphereFaceLabel ?? GetFace(second.Face).SurfaceLabel as SphereFaceLabel;
        if (cylinder is null || sphere is null || Math.Abs(sphere.Radius - radius) <= Tolerance) return false;
        if (end.OffsetCollapses) zone = new BrepCollapsedBallZone.Open(cylinder.Radius);
        else if (cylinder.Radius - radius > Tolerance) zone = new BrepCollapsedBallZone.Unclassified();
        return zone is not null;
    }
}
