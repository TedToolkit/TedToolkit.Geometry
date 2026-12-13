// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Connects the two shared turn sections following blend/fillet_executive/p3.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal readonly record struct ConicalNotchRoundRail(BrepTrim Trim, bool RetainedRunsForward);

    internal readonly record struct ConicalNotchTurnEdgeIds(BrepEdgeId Upper, BrepEdgeId Lower,
        bool RetainedConeRunsForwardOnLower);

    internal sealed record ConicalNotchRoundFaces(BrepLoop ConeLoop, BrepFace ConeFace, BrepLoop NotchLoop,
        BrepFace NotchFace);

    internal static bool TryPrepareConicalNotchRoundFaces(ExactRoundBuilder.PreparedConicalNotchTurns turns,
        List<BrepEdge> edges, IReadOnlyList<ConicalNotchRoundRail> coneRails, IReadOnlyList<ConicalNotchRoundRail> notchRails,
        ConicalNotchTurnEdgeIds first, ConicalNotchTurnEdgeIds second, BrepLoopId coneLoopId, BrepLoopId notchLoopId,
        CancellationToken cancellationToken, out ConicalNotchRoundFaces? prepared)
    {
        prepared = null;
        cancellationToken.ThrowIfCancellationRequested();
        if (coneRails.Count < 2 || notchRails.Count < 2 || coneLoopId == notchLoopId ||
            !MatchesTurn(first, turns.First) || !MatchesTurn(second, turns.Second))
            return false;

        var coneBoundary = coneRails.Select(UseOppositeRetained).ToList();
        var notchBoundary = notchRails.Select(UseOppositeRetained).ToList();
        if (!TryOrder(coneBoundary,
                [
                    new(first.Upper, null, false, turns.First.BetweenRounds.FirstTrim),
                    new(second.Upper, null, false, turns.Second.BetweenRounds.FirstTrim),
                ], out var coneCycle))
            return false;

        // The two rounds use the same upper section edge in opposite material directions.
        notchBoundary.Add(Reverse(UseOn(coneCycle, first.Upper)) with
        {
            ParameterCurve = turns.First.BetweenRounds.SecondTrim,
        });
        notchBoundary.Add(Reverse(UseOn(coneCycle, second.Upper)) with
        {
            ParameterCurve = turns.Second.BetweenRounds.SecondTrim,
        });
        notchBoundary.Add(new(first.Lower, null, first.RetainedConeRunsForwardOnLower,
            turns.First.BetweenConeAndNotchRound.SecondTrim));
        notchBoundary.Add(new(second.Lower, null, second.RetainedConeRunsForwardOnLower,
            turns.Second.BetweenConeAndNotchRound.SecondTrim));
        if (!TryOrder(notchBoundary, [], out var notchCycle) ||
            !TryBuildFace(coneCycle, turns.ConeRound, coneLoopId, out var coneLoop, out var coneFace) ||
            !TryBuildFace(notchCycle, turns.NotchRound, notchLoopId, out var notchLoop, out var notchFace))
            return false;

        prepared = new(coneLoop, coneFace, notchLoop, notchFace);
        return true;

        bool MatchesTurn(ConicalNotchTurnEdgeIds ids, ExactRoundBuilder.ConicalNotchTurn turn) =>
            MatchesTrace(ids.Upper, turn.BetweenRounds) && MatchesTrace(ids.Lower, turn.BetweenConeAndNotchRound) &&
            edges[ids.Upper.Index].EndVertex is { } meeting && edges[ids.Lower.Index].StartVertex == meeting;

        bool MatchesTrace(BrepEdgeId id, ExactRoundBuilder.ConicalNotchTurnTrace trace) =>
            (uint)id.Index < (uint)edges.Count && ReferenceEquals(edges[id.Index].Curve, trace.Curve) &&
            edges[id.Index].Interval.HasSameBounds(trace.Curve.DomainStart, trace.Curve.DomainEnd);

        bool TryOrder(List<BrepTrim> fixedTrims, BrepTrim[] freeTrims, out BrepTrim[] cycle)
        {
            cycle = [];
            var all = fixedTrims.Concat(freeTrims).ToArray();
            var seen = new HashSet<BrepEdgeId>();
            foreach (var trim in all)
            {
                if (trim.Edge is not { } id || (uint)id.Index >= (uint)edges.Count || !seen.Add(id))
                    return false;
                var edge = edges[id.Index];
                if (edge.StartVertex is null || edge.EndVertex is null || edge.StartVertex == edge.EndVertex ||
                    !edge.Interval.HasSameBounds(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd))
                    return false;
            }

            var available = all.Skip(1).ToList();
            var ordered = new List<BrepTrim>(all.Length) { all[0] };
            while (available.Count > 0)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var end = End(ordered[^1]);
                var next = -1;
                BrepTrim use = default;
                for (var i = 0; i < available.Count; i++)
                {
                    var candidate = available[i];
                    if (Start(candidate) != end)
                    {
                        if (!freeTrims.Any(free => free.Edge == candidate.Edge) || End(candidate) != end)
                            continue;
                        candidate = Reverse(candidate);
                    }
                    if (next >= 0)
                        return false;
                    next = i;
                    use = candidate;
                }
                if (next < 0)
                    return false;
                available.RemoveAt(next);
                ordered.Add(use);
            }
            cycle = ordered.ToArray();
            return IsWindowTrimCycle(cycle, edges) && ordered.Select(Start).Distinct().Count() == ordered.Count;
        }

        bool TryBuildFace(BrepTrim[] cycle, BSplineSurface form, BrepLoopId loopId, out BrepLoop loop, out BrepFace face)
        {
            loop = new(cycle);
            face = null!;
            var resolution = FaceUvRegion.ReadResolution(form.ActiveSurfaceBounds);
            var winding = ReadLoopOrientation(loop, resolution, cancellationToken, requireConnected: true, out _);
            if (winding is not (BrepLoopOrientation.Clockwise or BrepLoopOrientation.Counterclockwise))
                return false;

            // Normalize the modeled outer loop to the UV convention without changing the material orientation.
            var reverse = winding == BrepLoopOrientation.Clockwise;
            if (reverse)
            {
                Array.Reverse(cycle);
                for (var i = 0; i < cycle.Length; i++)
                    cycle[i] = Reverse(cycle[i]);
                loop = new(cycle);
            }
            face = new(form, [loopId], reverse);
            return true;
        }

        BrepVertexId? Start(BrepTrim trim) => trim.IsReversed ?
            edges[trim.Edge!.Value.Index].EndVertex : edges[trim.Edge!.Value.Index].StartVertex;

        BrepVertexId? End(BrepTrim trim) => trim.IsReversed ?
            edges[trim.Edge!.Value.Index].StartVertex : edges[trim.Edge!.Value.Index].EndVertex;

        static BrepTrim UseOppositeRetained(ConicalNotchRoundRail rail) =>
            rail.Trim with { IsReversed = rail.RetainedRunsForward };

        static BrepTrim Reverse(BrepTrim trim) => trim with { IsReversed = !trim.IsReversed };

        static BrepTrim UseOn(BrepTrim[] cycle, BrepEdgeId edge) => cycle.Single(trim => trim.Edge == edge);
    }
}
