// Adapts SolidCore's seam recut to the two retained support loops of the conical notch turn.

using System.Diagnostics.CodeAnalysis;
using Turns = TedToolkit.Geometry.ExactRoundBuilder.PreparedConicalNotchTurns;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal readonly record struct ConicalNotchWallUse(BrepEdgeId Edge, ICurve3d Trim);

    internal sealed record ConicalNotchRetainedWallLoop(BrepLoopId Id, BrepLoop Loop, int[] OldTrimSlots);

    internal sealed record ConicalNotchRetainedWallLoops(ConicalNotchRetainedWallLoop Cone, ConicalNotchRetainedWallLoop Notch);

    // The caller owns the new vertices and edge slots. Only the two retained outer loops are returned.
    // Rail pieces are supplied in first-to-second turn order regardless of their stored edge direction.
    internal bool TryRewriteConicalNotchRetainedWallLoops(BrepFaceId cap, BrepFaceId cone, BrepFaceId notch,
        BrepEdgeId coneGuide, IReadOnlyList<BrepEdgeId> notchGuides, Turns turns, ConicalNotchWallRails rails,
        ConicalNotchRetainedSide first, ConicalNotchRetainedSide second, BrepVertexId firstS, BrepVertexId secondS,
        ConicalNotchWallUse firstLower, ConicalNotchWallUse secondLower, IReadOnlyList<ConicalNotchWallUse> coneRails,
        IReadOnlyList<ConicalNotchWallUse> notchRails, IReadOnlyList<BrepEdge> edges, double tolerance,
        [NotNullWhen(true)] out ConicalNotchRetainedWallLoops? result, CancellationToken cancellationToken = default)
    {
        result = null;
        cancellationToken.ThrowIfCancellationRequested();
        var room = Math.Min(tolerance, Tolerance / 16);
        if (!(room > 0 && double.IsFinite(room)) || first.Source == second.Source || first.Mouth == second.Mouth ||
            turns.First.HeldSide.Edge != first.Source || turns.Second.HeldSide.Edge != second.Source ||
            turns.First.HeldSide.Parameter != (first.MouthAtStart ? first.Interval.Min : first.Interval.Max) ||
            turns.Second.HeldSide.Parameter != (second.MouthAtStart ? second.Interval.Min : second.Interval.Max) ||
            firstS == secondS || firstS == first.Remote || firstS == second.Remote ||
            secondS == first.Remote || secondS == second.Remote || coneRails.Count == 0 || notchRails.Count == 0 ||
            !MatchesHeldSide(first, firstS) || !MatchesHeldSide(second, secondS))
            return false;

        var oldNotch = new HashSet<BrepEdgeId>(notchGuides);
        if (oldNotch.Count == 0 || oldNotch.Count != notchGuides.Count || oldNotch.Contains(coneGuide))
            return false;
        ConicalNotchWallUse[] coneBoundary = [firstLower, .. coneRails, secondLower];
        if (coneBoundary.Concat(notchRails).Select(use => use.Edge).Distinct().Count() != coneBoundary.Length + notchRails.Count)
            return false;

        try
        {
            if (!TryBuild(cone, [coneGuide], coneBoundary, first.ConeTrim, second.ConeTrim, out var coneLoop) ||
                !TryBuild(notch, oldNotch, notchRails, first.NotchTrim, second.NotchTrim, out var notchLoop))
                return false;
            result = new(coneLoop, notchLoop);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }

        bool TryBuild(BrepFaceId wallId, HashSet<BrepEdgeId> removed, IReadOnlyList<ConicalNotchWallUse> inserted,
            BrepTrim firstTrim, BrepTrim secondTrim, [NotNullWhen(true)] out ConicalNotchRetainedWallLoop? resultLoop)
        {
            resultLoop = null;
            var face = GetFace(wallId);
            if (face.Loops is not [var id] || GetLoop(id) is not { Vertex: null } oldLoop ||
                !removed.All(edge => HasWindowRadialPair(edge, cap, wallId)))
                return false;
            var count = oldLoop.TrimCount;
            var oldTrims = new BrepTrim[count];
            var selected = new bool[count];
            var occurrences = 0;
            for (var i = 0; i < count; i++)
            {
                oldTrims[i] = oldLoop.GetTrim(i);
                if (oldTrims[i].Edge is not { } edge)
                    return false;
                if (removed.Contains(edge))
                {
                    selected[i] = true;
                    occurrences++;
                }
            }

            if (occurrences != removed.Count || occurrences >= count ||
                removed.Any(edge => oldTrims.Count(trim => trim.Edge == edge) != 1))
                return false;
            var head = -1;
            for (var i = 0; i < count; i++)
            {
                if (!selected[i] || selected[(i + count - 1) % count])
                    continue;
                if (head >= 0)
                    return false;
                head = i;
            }
            if (head < 0)
                return false;
            var tail = (head + occurrences - 1) % count;
            var start = StartOfBandTrim(oldTrims[head]);
            var end = EndOfBandTrim(oldTrims[tail]);
            var forward = (start, end) == (first.Mouth, second.Mouth);
            if (!forward && (start, end) != (second.Mouth, first.Mouth))
                return false;
            var preceding = oldTrims[(head + count - 1) % count];
            var following = oldTrims[(tail + 1) % count];
            if (preceding.Edge != (forward ? first.Source : second.Source) ||
                following.Edge != (forward ? second.Source : first.Source) ||
                EndOfBandTrim(preceding) != start || StartOfBandTrim(following) != end ||
                !HeldTrimMatches(firstTrim, first.Source) || !HeldTrimMatches(secondTrim, second.Source))
                return false;

            var target = face.NurbsForm;
            var domain = face.ModeledDomain ?? target.ActiveSurfaceBounds;
            var trims = new List<BrepTrim>(count - occurrences + inserted.Count);
            var slots = new int[count];
            Array.Fill(slots, -1);
            var begin = Array.IndexOf(selected, false);
            for (var i = 0; i < count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var slot = (begin + i) % count;
                if (slot == head)
                {
                    if (!AppendNewBoundary())
                        return false;
                }
                else if (!selected[slot])
                {
                    slots[slot] = trims.Count;
                    var trim = oldTrims[slot];
                    trims.Add(trim.Edge == first.Source ? firstTrim : trim.Edge == second.Source ? secondTrim : trim);
                }
            }
            if (!FormsCycle(trims))
                return false;
            resultLoop = new(id, new(trims.ToArray(), oldLoop.Vertex), slots);
            return true;

            bool HeldTrimMatches(BrepTrim replacement, BrepEdgeId source)
            {
                var originals = oldTrims.Where(trim => trim.Edge == source).ToArray();
                var clock = edges[source.Index].Interval;
                return originals is [var original] && replacement.Edge == source &&
                    original.IsReversed == replacement.IsReversed &&
                    clock.HasSameBounds(replacement.ParameterCurve.DomainStart, replacement.ParameterCurve.DomainEnd);
            }

            bool AppendNewBoundary()
            {
                var current = forward ? firstS : secondS;
                for (var i = 0; i < inserted.Count; i++)
                {
                    var use = inserted[forward ? i : inserted.Count - i - 1];
                    if (use.Edge.Index < _edges.Length || use.Edge.Index >= edges.Count ||
                        edges[use.Edge.Index] is not { StartVertex: { } a, EndVertex: { } b } edge || a == b ||
                        a != current && b != current ||
                        !edge.Interval.HasSameBounds(use.Trim.DomainStart, use.Trim.DomainEnd) || !ProvesLift(use, edge))
                        return false;
                    var reverse = b == current;
                    trims.Add(new(use.Edge, null, reverse, use.Trim));
                    current = reverse ? a : b;
                }
                return current == (forward ? secondS : firstS);
            }

            bool ProvesLift(ConicalNotchWallUse use, BrepEdge edge)
            {
                // Fit certificates are measured on individual Bézier pieces before exact concatenation.
                // Reuse them only on their unchanged spatial curve, guide, chart, and complete clock.
                if (wallId == cone && ReferenceEquals(face.Surface, turns.LowerConeSupport) && domain == turns.LowerConeDomain &&
                    (MatchesLower(turns.First.BetweenConeAndNotchRound) || MatchesLower(turns.Second.BetweenConeAndNotchRound)))
                    return true;

                var rail = wallId == cone ? rails.Cone : rails.Notch;
                if (ReferenceEquals(target, rail.WallSupport) && domain == rail.WallDomain &&
                    ReferenceEquals(edge.Curve, rail.Curve) && ReferenceEquals(use.Trim, rail.WallTrim) &&
                    edge.Interval == rail.Interval && rail.WallLift <= room)
                    return true;

                return CurveGapQueries.TryBoundLiftGapInDomain(edge.Curve, use.Trim, target, domain, edge.Interval,
                    room, cancellationToken, out var lift, usePolynomialPieces: true) && lift <= room;

                bool MatchesLower(ExactRoundBuilder.ConicalNotchTurnTrace trace) =>
                    ReferenceEquals(edge.Curve, trace.Curve) && ReferenceEquals(use.Trim, trace.FirstTrim) &&
                    edge.Interval.HasSameBounds(trace.Curve.DomainStart, trace.Curve.DomainEnd) && trace.FirstLift <= room;
            }
        }

        bool FormsCycle(List<BrepTrim> trims)
        {
            BrepVertexId? firstVertex = null, previous = null;
            foreach (var trim in trims)
            {
                if (trim.Edge is not { } id || (uint)id.Index >= (uint)edges.Count ||
                    edges[id.Index] is not { StartVertex: { } a, EndVertex: { } b })
                    return false;
                var start = trim.IsReversed ? b : a;
                var end = trim.IsReversed ? a : b;
                if (previous.HasValue && previous != start)
                    return false;
                firstVertex ??= start;
                previous = end;
            }
            return firstVertex.HasValue && previous == firstVertex;
        }

        bool MatchesHeldSide(ConicalNotchRetainedSide held, BrepVertexId station)
        {
            if ((uint)held.Source.Index >= (uint)_edges.Length || held.Source.Index >= edges.Count)
                return false;
            var expected = held.EdgeAt(station);
            var actual = edges[held.Source.Index];
            return ReferenceEquals(actual.Curve, expected.Curve) && actual.Interval == expected.Interval &&
                actual.StartVertex == expected.StartVertex && actual.EndVertex == expected.EndVertex &&
                actual.Tolerance == expected.Tolerance && actual.MassAttribute == expected.MassAttribute &&
                ReferenceEquals(actual.CurveLabel, expected.CurveLabel) && actual.RayTraversalIsReversed == expected.RayTraversalIsReversed &&
                actual.IsNativeBareLine == expected.IsNativeBareLine && actual.NativeLineBasis == expected.NativeLineBasis;
        }
    }
}
