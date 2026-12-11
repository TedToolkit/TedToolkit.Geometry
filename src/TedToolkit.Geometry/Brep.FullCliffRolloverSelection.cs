// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the sharp guide selection in fillet_solver/p3.rs::process_full_roll_over and its tangency test in p1.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Represents the original guide boundary selected for a full cliff rollover.</summary>
/// <param name="FirstBoundaryUse">The nearest guide trim in its face's natural loop orientation.</param>
/// <param name="BoundaryEdgeCount">The number of trims in the guide's outer loop.</param>
/// <param name="ReverseBoundary">Whether the rail runs against the guide's natural order.</param>
/// <param name="TrimSideFaces">Whether the selected fillet sector requires trimming the side faces.</param>
public readonly record struct FullCliffRolloverGuide(BrepEdgeUseReference FirstBoundaryUse, int BoundaryEdgeCount,
    bool ReverseBoundary, bool TrimSideFaces);

public sealed partial class Brep
{
    /// <summary>Selects the start, direction, and side-face treatment of a full sharp rollover.</summary>
    /// <param name="rail">The off-face rail on its original supporting surface.</param>
    /// <param name="filletedEdge">The original blend guide edge in this body.</param>
    /// <param name="filletedSide">The oriented face use selecting the sector on that edge.</param>
    /// <param name="guide">The selected guide on success.</param>
    /// <param name="tangencyToleranceRadians">The angular tangency tolerance in [0, π/2].</param>
    /// <param name="cancellationToken">Cancels the projections and sector evaluation.</param>
    /// <returns>True when a sharp outer loop and the selected sector determine the guide.</returns>
    /// <remarks>Compares distances to the rail start in natural loop order, keeping the first exact tie.
    /// The dot product with the nearest edge's intrinsic tangent determines the traversal direction.
    /// A tangent boundary requires a different rollover recovery.</remarks>
    /// <exception cref="ArgumentNullException">The rail or its curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The rail interval, an entity ID, or the angular tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TrySelectFullCliffRollover(BlendRolloverRail rail, BrepEdgeId filletedEdge, BrepFaceUse filletedSide,
        out FullCliffRolloverGuide guide,
        double tangencyToleranceRadians = .001, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(rail);
        ArgumentNullException.ThrowIfNull(rail.Curve);
        ValidateSectorAngle(tangencyToleranceRadians);
        if ((uint)rail.Face.Index >= (uint)_faces.Length)
            throw new ArgumentOutOfRangeException(nameof(rail));
        if ((uint)filletedEdge.Index >= (uint)_edges.Length)
            throw new ArgumentOutOfRangeException(nameof(filletedEdge));
        var interval = rail.Interval ?? new(rail.Curve.DomainStart, rail.Curve.DomainEnd);
        if (!(interval.Length > 0 && double.IsFinite(interval.Length) &&
            interval.Min >= rail.Curve.DomainStart && interval.Max <= rail.Curve.DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(rail));
        cancellationToken.ThrowIfCancellationRequested();
        guide = default;
        var face = GetFace(rail.Face);
        var filleted = GetRadialEdgeUses(filletedEdge);
        if (face.Loops.IsEmpty || filleted.Length != 2 || filleted[0].Face == filleted[1].Face ||
            (filleted[0].Face != rail.Face && filleted[1].Face != rail.Face))
            return false;
        var occurrence = filleted[filleted[0].Face == filletedSide.Face ? 0 : 1];
        if (occurrence.Face != filletedSide.Face)
            return false;

        try
        {
            if (IsRadialSectorConvex(occurrence, filletedSide, 10, cancellationToken: cancellationToken) is not { } convex)
                return false;
            var atStart = rail.Curve.EvaluateJet(interval.Min, SplineKnotSide.Right);
            if (!atStart.FirstDerivative.TryNormalizeDirection(out var travel))
                return false;
            var loop = GetLoop(face.Loops[0]);
            var nearestDistance = double.PositiveInfinity;
            BrepEdgeUseReference? nearest = null;
            var reverse = false;
            for (var i = 0; i < loop.TrimCount; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var trim = loop.GetTrim(i);
                if (trim.Edge is not { } edge ||
                    !TryMeasureCliffTangency(edge, tangencyToleranceRadians, out var tangentBoundary, out _) || tangentBoundary)
                    return false;
                if (ClosestPointOnEdge(edge, atStart.Position) is not { EdgeParameter: { } t } hit ||
                    hit.Distance >= nearestDistance)
                    continue;
                if (!TryGetEdgeTangent(edge, t, out var tangent))
                    return false;
                nearestDistance = hit.Distance;
                nearest = new(rail.Face, 0, i, trim.IsReversed);
                reverse = (travel.Dot(tangent) <= 0) != trim.IsReversed;
            }
            if (nearest is not { } first)
                return false;
            guide = new(first, loop.TrimCount, reverse, TrimSideFaces: !convex);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    /// <summary>Classifies a closed blend's rails, selects the full cliff guide, and replaces its guide face.</summary>
    /// <param name="blend">The bounded blend surface of the already traced self-meeting closed blend.</param>
    /// <param name="filletedEdge">The original guide edge.</param>
    /// <param name="filletedSide">The oriented face use selecting the sector on that edge.</param>
    /// <param name="first">The first rail on its original support.</param>
    /// <param name="second">The second rail on its original support.</param>
    /// <param name="extensionDistance">The finite positive tangent extension in model units if the sector requires new side patches.</param>
    /// <param name="body">The closed solid on success.</param>
    /// <param name="tolerance">The finite positive model-space tolerance.</param>
    /// <param name="tangencyToleranceRadians">The angular tangency tolerance in [0, π/2].</param>
    /// <param name="cancellationToken">Cancels analysis, selection, and insertion.</param>
    /// <returns>True when one whole rail leaves its face and the selected recovery closes the result.</returns>
    /// <remarks>Use this entry point for a self-meeting closed blend with both rails already traced.
    /// The rail whose whole interval leaves its face identifies the guide to replace.</remarks>
    /// <exception cref="ArgumentNullException">A required surface, rail, or curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An ID, rail interval, distance, or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryRecoverFullCliffRollover(BSplineSurface blend, BrepEdgeId filletedEdge, BrepFaceUse filletedSide,
        BlendRolloverRail first, BlendRolloverRail second, double extensionDistance, [NotNullWhen(true)] out Brep? body, double tolerance = 1e-6,
        double tangencyToleranceRadians = .001, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(blend);
        if (!(extensionDistance > 0 && double.IsFinite(extensionDistance)))
            throw new ArgumentOutOfRangeException(nameof(extensionDistance));
        if ((uint)filletedEdge.Index >= (uint)_edges.Length)
            throw new ArgumentOutOfRangeException(nameof(filletedEdge));
        ValidateSectorAngle(tangencyToleranceRadians);
        body = null;
        if (!TryAnalyzeBlendRollover(first, second, meetsAtClosedCorner: true, out var analysis, tolerance, cancellationToken) ||
            analysis.Kind != BlendRolloverKind.Full || analysis.First.IsOutside == analysis.Second.IsOutside)
            return false;
        var rail = analysis.First.IsOutside ? first : second;
        if (!TrySelectFullCliffRollover(rail, filletedEdge, filletedSide, out var guide, tangencyToleranceRadians, cancellationToken))
            return false;
        return guide.TrimSideFaces
            ? TryReplaceGuideFaceByTrimmingCliffSides(blend, guide.FirstBoundaryUse, out body, guide.ReverseBoundary, tolerance, cancellationToken)
            : TryReplaceGuideFaceWithCliffRollover(blend, guide.FirstBoundaryUse, extensionDistance, out body,
                guide.ReverseBoundary, tolerance, cancellationToken);
    }

    private bool TryMeasureCliffTangency(BrepEdgeId edge, double angleToleranceRadians, out bool tangent, out bool opposing) =>
        TryMeasureCliffTangencyAt(edge, GetEdge(edge).Interval.Evaluate(.34), angleToleranceRadians, out tangent, out opposing);

    private bool TryMeasureCliffTangencyAt(BrepEdgeId edge, double parameter, double angleToleranceRadians, out bool tangent, out bool opposing)
    {
        tangent = opposing = false;
        var radial = GetRadialEdgeUses(edge);
        if (radial.Length != 2 || radial[0].Face == radial[1].Face)
            return false;
        if (!TryGetEdgeUseBinormal(radial[0], parameter, new(radial[0].Face, false), out var a, projectWhenTrimMissing: true) ||
            !TryGetEdgeUseBinormal(radial[1], parameter, new(radial[1].Face, false), out var b, projectWhenTrimMissing: true))
            return false;
        tangent = Math.Abs(b.Binormal.Dot(a.FaceNormal)) <= Math.Cos(Math.PI / 2 - angleToleranceRadians);
        opposing = a.FaceNormal.Dot(b.FaceNormal) < 0;
        return true;
    }
}
