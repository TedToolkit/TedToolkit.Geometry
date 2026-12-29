// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts engine/src/cmd/sketch_modify.rs::{offset_pool, chain, EndIndex}.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry.Sketch;

/// <summary>The chain through the first offset pick and the disposition of the other picks.</summary>
/// <param name="Sources">The ordered walk, including any short line that a side might omit.</param>
/// <param name="Closed">Whether both ends join or the source has no open ends.</param>
/// <param name="Strays">Extra picks touching a closed shape that was complete before they were picked.</param>
/// <param name="Remaining">Picks that can seed subsequent groups, in the original pick order.</param>
public sealed record SketchOffsetWalk2d(ImmutableArray<SketchOffsetSource2d> Sources, bool Closed,
    ImmutableArray<SketchCurveRef2d> Strays, ImmutableArray<SketchCurveRef2d> Remaining)
{
    /// <summary>Replays the selected group at one or two signed distances on the same sketch.</summary>
    /// <param name="source">The accepted sketch pose used for selection.</param>
    /// <param name="distance">Primary distance, positive toward the left of the walk.</param>
    /// <param name="result">The shared pose of all sides, or null when the replay is refused.</param>
    /// <param name="symmetric">Build the equally spaced positive and negative sides, in that order.</param>
    /// <param name="secondDistance">An independent positive distance for the opposite side.</param>
    /// <param name="cancellationToken">Cancels assembly and solving.</param>
    /// <returns>True when the whole chain is accepted. Single curves require a separate offset.</returns>
    /// <remarks>A gap of up to 0.0001 can select a neighbor. Each offset still has to meet the
    /// tighter reconstruction and certification tolerances.</remarks>
    /// <exception cref="ArgumentException">The source addresses or side options are invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryReplay(SketchSolveRequest2d source, double distance, [NotNullWhen(true)] out SketchOffsetChainReplay2d? result,
        bool symmetric = false, double? secondDistance = null, CancellationToken cancellationToken = default)
    {
        result = null;
        cancellationToken.ThrowIfCancellationRequested();
        return Sources.Length >= (Closed ? 3 : 2) && Sources.Length <= 500 &&
            SketchConstraintSolver.TryReplayOffsetChain(source, Sources.AsSpan(), distance, Closed, out result, symmetric,
                secondDistance, cancellationToken);
    }
}

public static partial class SketchConstraintSolver
{
    /// <summary>Walks one offset group from the first pick on a fixed snapshot of eligible curves.</summary>
    /// <param name="source">Sketch geometry and coincident relations at selection time.</param>
    /// <param name="picks">Distinct curves in pick order, starting with the seed.</param>
    /// <param name="eligible">The original curve pool, excluding earlier offset outputs created in the same command.</param>
    /// <param name="followChain">Walk unpicked curves of the seed's construction category as well.</param>
    /// <param name="construction">Curve addresses marked as construction geometry by the caller.</param>
    /// <param name="cancellationToken">Cancels endpoint indexing or traversal.</param>
    /// <returns>The first group, its stray picks and the remaining selection.</returns>
    /// <remarks>At a branch only a unique picked continuation wins. The first prefix that closes takes precedence.
    /// To select another group, use the remaining picks with the original eligible pool.</remarks>
    /// <exception cref="ArgumentException">A selection or pool is empty, repeats a curve or omits a pick.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A curve or point address is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static SketchOffsetWalk2d SelectOffsetWalk(SketchSolveRequest2d source, ReadOnlySpan<SketchCurveRef2d> picks,
        ReadOnlySpan<SketchCurveRef2d> eligible, bool followChain = true, ReadOnlySpan<SketchCurveRef2d> construction = default,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (picks.IsEmpty)
            throw new ArgumentException("Choose a seed curve.", nameof(picks));
        var pending = new HashSet<SketchCurveRef2d>();
        foreach (var pick in picks)
            if (!pending.Add(pick))
                throw new ArgumentException("Each pick must occur once.", nameof(picks));
        var auxiliary = new HashSet<SketchCurveRef2d>(construction.ToArray());
        var sameKind = auxiliary.Contains(picks[0]);
        var pool = new List<SketchCurveRef2d>();
        var seen = new HashSet<SketchCurveRef2d>();
        foreach (var curve in eligible)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!ContainsCurve(source, curve))
                throw new ArgumentOutOfRangeException(nameof(eligible));
            if (!seen.Add(curve))
                throw new ArgumentException("The eligible pool must contain distinct curves.", nameof(eligible));
            if (followChain && auxiliary.Contains(curve) == sameKind)
                pool.Add(curve);
        }
        if (!pending.IsSubsetOf(seen))
            throw new ArgumentException("Every pick must belong to the original snapshot.", nameof(picks));
        if (!followChain)
            pool = [.. picks];
        return new OffsetWalkIndex(source, pool, cancellationToken).Select(picks);
    }

    private sealed class OffsetWalkIndex
    {
        private const double Join = 1e-4;
        private const double Cell = 10 * Join;
        private const int ClosingTries = 64;
        private readonly Dictionary<SketchCurveRef2d, (int Start, int End)> _ends = [];
        private readonly Dictionary<(long, long), List<SketchCurveRef2d>> _cells = [];
        private readonly Dictionary<int, Point2d> _locations = [];
        private readonly CancellationToken _cancellation;

        public OffsetWalkIndex(SketchSolveRequest2d source, List<SketchCurveRef2d> pool, CancellationToken cancellation)
        {
            _cancellation = cancellation;
            foreach (var constraint in source.PointConstraints)
                if (constraint.Kind == PointConstraintKind.Coincident &&
                    ((uint)constraint.First >= source.Points.Length || (uint)constraint.Second >= source.Points.Length))
                    throw new ArgumentOutOfRangeException(nameof(source), "Missing point in a coincident relation.");
            var groups = CoincidentPoints(source);
            foreach (var curve in pool)
            {
                cancellation.ThrowIfCancellationRequested();
                var ends = CurveEnds(source, source.Arcs, curve);
                if (ends.Length != 2)
                    continue;
                var start = Register(ends[0], source, groups, curve);
                var end = Register(ends[1], source, groups, curve);
                _ends.Add(curve, (start, end));
            }
        }

        private int Register(int index, SketchSolveRequest2d source, CoordinateGroups groups, SketchCurveRef2d curve)
        {
            if ((uint)index >= source.Points.Length)
                throw new ArgumentOutOfRangeException(nameof(source), "Missing offset endpoint.");
            var root = groups.GetCoordinate(index).Root;
            var point = source.Points[root].Position;
            if (!IsCoordinateValid(point.X) || !IsCoordinateValid(point.Y))
                throw new ArgumentOutOfRangeException(nameof(source), "Offset endpoint outside sketch range.");
            _locations[root] = point;
            var key = Bucket(point);
            if (!_cells.TryGetValue(key, out var list))
                _cells.Add(key, list = []);
            list.Add(curve);
            return root;
        }

        private static (long, long) Bucket(Point2d point) => ((long)Math.Floor(point.X / Cell), (long)Math.Floor(point.Y / Cell));

        private bool Meets(int a, int b) => a == b || _locations[a].DistanceTo(_locations[b]) <= Join;

        private IEnumerable<SketchCurveRef2d> Nearby(int at)
        {
            var (x, y) = Bucket(_locations[at]);
            var seen = new HashSet<SketchCurveRef2d>();
            for (var i = x - 1; i <= x + 1; i++)
            {
                for (var j = y - 1; j <= y + 1; j++)
                {
                    if (!_cells.TryGetValue((i, j), out var curves))
                        continue;
                    foreach (var curve in curves)
                    {
                        var ends = _ends[curve];
                        if (seen.Add(curve) && (Meets(ends.Start, at) || Meets(ends.End, at)))
                            yield return curve;
                    }
                }
            }
        }

        public SketchOffsetWalk2d Select(ReadOnlySpan<SketchCurveRef2d> picks)
        {
            if (!_ends.TryGetValue(picks[0], out var seed))
                return new([new(picks[0])], true, [], [.. picks[1..]]);

            var picked = new HashSet<SketchCurveRef2d>();
            var attempts = 0;
            foreach (var pick in picks)
            {
                picked.Add(pick);
                if (picked.Count != 1 && (!_ends.TryGetValue(pick, out var edge) ||
                    !Nearby(edge.Start).Skip(2).Any() && !Nearby(edge.End).Skip(2).Any()))
                    continue;
                if (attempts++ == ClosingTries)
                    break;
                var trial = Walk(picks[0], seed, picked);
                if (trial.Closed)
                    return Group(picks, trial.Curves, true);
            }
            foreach (var pick in picks)
                picked.Add(pick);
            var last = Walk(picks[0], seed, picked);
            return Group(picks, last.Curves, last.Closed);
        }

        private (List<SketchOffsetSource2d> Curves, bool Closed) Walk(SketchCurveRef2d first,
            (int Start, int End) seed, HashSet<SketchCurveRef2d> picked)
        {
            var used = new HashSet<SketchCurveRef2d> { first };
            var ahead = new List<SketchOffsetSource2d> { new(first) };
            var tail = Follow(seed.End, ahead, true);
            if (ahead.Count > 1 && Meets(tail, seed.Start))
                return (ahead, true);
            var behind = new List<SketchOffsetSource2d>();
            var head = Follow(seed.Start, behind, false);
            var closed = behind.Count > 0 && Meets(head, tail);
            behind.Reverse();
            behind.AddRange(ahead);
            return (behind, closed);

            int Follow(int at, List<SketchOffsetSource2d> order, bool aheadOfSeed)
            {
                var from = first;
                while (used.Count <= 10_000)
                {
                    _cancellation.ThrowIfCancellationRequested();
                    SketchCurveRef2d? next = null;
                    var alternatives = 0;
                    var choices = 0;
                    foreach (var other in Nearby(at))
                    {
                        if (other == from)
                            continue;
                        if (++alternatives == 1)
                            next = other;
                        if (picked.Contains(other))
                        {
                            next = other;
                            if (++choices > 1)
                                break;
                        }
                    }
                    if (next is not { } candidate || alternatives > 1 && choices != 1 || !used.Add(candidate))
                        break;
                    var (a, b) = _ends[candidate];
                    var forward = Meets(aheadOfSeed ? a : b, at);
                    order.Add(new(candidate, forward));
                    at = forward == aheadOfSeed ? b : a;
                    from = candidate;
                }
                return at;
            }
        }

        private SketchOffsetWalk2d Group(ReadOnlySpan<SketchCurveRef2d> picks, List<SketchOffsetSource2d> curves, bool closed)
        {
            var used = curves.Select(item => item.Curve).ToHashSet();
            var touches = new HashSet<SketchCurveRef2d>();
            if (closed)
                foreach (var curve in used)
                {
                    _cancellation.ThrowIfCancellationRequested();
                    var (a, b) = _ends[curve];
                    touches.UnionWith(Nearby(a));
                    touches.UnionWith(Nearby(b));
                }
            var strays = ImmutableArray.CreateBuilder<SketchCurveRef2d>();
            var remaining = ImmutableArray.CreateBuilder<SketchCurveRef2d>();
            foreach (var pick in picks)
                if (!used.Contains(pick))
                    (touches.Contains(pick) ? strays : remaining).Add(pick);
            return new([.. curves], closed, strays.ToImmutable(), remaining.ToImmutable());
        }
    }
}
