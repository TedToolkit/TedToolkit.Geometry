// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the two-leg concave pass in solidcore-ops/src/blend.rs::roll_over,
// using the regular End and the G1 Join in blend/fillet_corner/topology.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryConstructNativeCuspRollover(Brep source, BrepEdgeRound first, BrepEdgeRound second,
        double tolerance, CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? result, out BrepFaceId[] made)
    {
        result = null;
        made = [];
        cancellationToken.ThrowIfCancellationRequested();
        if (!TryReadMixedRoundRing(source, first.Edge, second.Edge, tolerance, 10 * Math.PI / 180, out var ring))
            return false;
        var (convex, concave) = ring.Convex == first.Edge ? (first, second) : (second, first);
        if (!TryConstructNativeCuspLead(source, ring, convex.Radius, tolerance, cancellationToken, out var lead, out var roundFace) ||
            !lead.TryReadMixedCuspRolloverPlan(concave.Edge, roundFace, cancellationToken, out var plan))
            return false;

        var radius = concave.Radius;
        var regularFit = ReadNativeCuspApproximationTolerance(lead, plan.Remnant, cancellationToken);
        var transitionFit = ReadNativeCuspApproximationTolerance(lead, plan.ConvexEndArc, cancellationToken);
        if (!(regularFit > 0 && double.IsFinite(regularFit) && transitionFit > 0 && double.IsFinite(transitionFit)) ||
            !TryConstructNativeCuspRegularRound(lead, plan, radius, regularFit, cancellationToken, out var regular) ||
            !TryPrepareNativeCuspEndFaces(lead, plan, regular, radius, out var round, out var cliff) ||
            round is null || cliff is null ||
            !TryFitNativeCuspRegularEnd(round, cliff, regular.CliffBoss, regular.CliffRoof, regularFit,
                cancellationToken, out var far) ||
            !TryTraceNativeCuspRollover(lead, plan, regular, radius, transitionFit, cancellationToken, out var rails) ||
            !TryFitNativeCuspTransitionSkin(rails, radius, transitionFit, cancellationToken, out var transition))
            return false;

        return TryPrepareNativeCuspSew(lead, plan, regular, round, cliff, far, rails, transition, radius, regularFit, transitionFit,
                cancellationToken, out var sew) &&
            TryPublishNativeCuspRollover(lead, plan, regular, sew, cancellationToken, out result, out made);
    }

    private static bool TryTraceNativeCuspRollover(Brep lead, Brep.MixedCuspRolloverPlan plan,
        NativeCuspRegularRound regular, double radius, double tolerance, CancellationToken cancellationToken,
        [NotNullWhen(true)] out RebuiltRoundRails? rails)
    {
        rails = null;
        var rib = plan.ConvexEndArc;
        var uses = lead.GetRadialEdgeUses(rib);
        if (uses is not [var left, var right] || (left.Face == plan.ConvexRoundFace) == (right.Face == plan.ConvexRoundFace))
            return false;
        var (cap, round) = left.Face == plan.ConvexRoundFace ? (right, left) : (left, right);
        var capFace = lead.GetFace(cap.Face);
        var roundFace = lead.GetFace(round.Face);
        if (capFace.SurfaceLabel is not CylinderFaceLabel capCylinder || roundFace.SurfaceLabel is not CylinderFaceLabel roundCylinder)
            return false;

        var cuspAtStart = lead.GetEdge(rib).StartVertex != plan.Joint;
        var capTrim = lead.GetLoop(capFace.Loops[cap.LoopIndex]).GetTrim(cap.TrimIndex).ParameterCurve;
        var roundTrim = lead.GetLoop(roundFace.Loops[round.LoopIndex]).GetTrim(round.TrimIndex).ParameterCurve;
        const double extension = .5;
        if (!capFace.Surface.TryDropPointFromSeed(regular.JoinBoss, ReadEnd(capTrim, !cuspAtStart), out var a,
                SurfacePointDropMode.Normal, tolerance) || a.Distance > tolerance ||
            !roundFace.Surface.TryDropPointFromSeed(regular.JoinRoof, ReadEnd(roundTrim, !cuspAtStart), out var b,
                SurfacePointDropMode.Normal, tolerance) || b.Distance > tolerance ||
            !lead.TryReadNativeCuspTraceReach(rib, radius, extension, cap, round, cancellationToken, out var reach, plan.Remnant))
            return false;

        var first = MakeNativeCuspOffsetCarrier(capFace.Surface, capCylinder, radius, extension, reach, reach.First);
        var second = MakeNativeCuspOffsetCarrier(roundFace.Surface, roundCylinder, radius, extension, reach, reach.Second,
            prepareReversedBoundary: true);
        return TryTraceNativeCuspOffset(first, second, ReadEnd(capTrim, cuspAtStart), ReadEnd(roundTrim, cuspAtStart),
            a.Parameters, b.Parameters, tolerance, 20 * Math.PI / 180, cancellationToken, out rails);

        static Point2d ReadEnd(ICurve3d trim, bool begin)
        {
            var uv = trim.Evaluate(begin ? trim.DomainStart : trim.DomainEnd);
            return new(uv.X, uv.Y);
        }
    }
}
