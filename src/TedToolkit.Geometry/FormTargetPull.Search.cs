// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-forms/src/form_clearance/raise.rs::{raise,take,Condition}.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Candidate scalar displacements from a signed surface clearance search.</summary>
/// <param name="Raises">Amount in model units for each supplied direction, in input order.</param>
/// <param name="Enough">The last successful coarse scan found no remaining low samples.</param>
/// <param name="Rounds">The number of whole-region inspections attempted, up to 40.</param>
public readonly record struct FormClearanceRaises(ImmutableArray<double> Raises, bool Enough, int Rounds);

public static partial class FormTargetPull
{
    /// <summary>Finds bounded additional motions of cage controls that improve the clearance of the limit surface.</summary>
    /// <param name="body">The solid or sheet used for measurements.</param>
    /// <param name="cage">The cage after fitting the pulled points.</param>
    /// <param name="faces">The affected cage faces, in inspection order.</param>
    /// <param name="offset">Signed clearance from the body, positive outside material.</param>
    /// <param name="tolerance">Positive allowed shortfall, in model units.</param>
    /// <param name="raises">Each column lists all control displacements caused by one unit of that raise.
    /// Repeated entries for one control add in the supplied order.</param>
    /// <param name="cap">Finite nonnegative upper bound on every raise.</param>
    /// <param name="remainingLooks">Available cell and point queries. The search reserves at least half for verification.</param>
    /// <param name="creases">Optional finite or permanent edge creases.</param>
    /// <param name="cornerSharpness">Optional sharpness per cage vertex.</param>
    /// <param name="controlError">Nonnegative uncertainty per control coordinate.</param>
    /// <param name="cancellationToken">Cancels the walk, response evaluation or constrained solve.</param>
    /// <returns>The best observed proposal, initially all zeros. Unsupported targets or goals leave it at zero.</returns>
    /// <remarks>After applying the proposal, call <see cref="CheckClearance"/> on the fitted cage to certify it.
    /// The search retains at most four new stations per face per round and 4,096 stations in total.</remarks>
    /// <exception cref="ArgumentException">A request, control displacement, face index or cage is invalid.</exception>
    /// <exception cref="OperationCanceledException">The search was cancelled.</exception>
    public static FormClearanceRaises FindClearanceRaises(Brep body, FormControlCage3d cage, ReadOnlySpan<int> faces,
        double offset, double tolerance, ReadOnlySpan<ImmutableArray<FormControlDisplacement>> raises, double cap,
        ref int remainingLooks, ReadOnlySpan<SubdivisionCrease> creases = default, ReadOnlySpan<double> cornerSharpness = default,
        double controlError = 0, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(cage);
        if (!(cap >= 0 && double.IsFinite(cap)))
            throw new ArgumentOutOfRangeException(nameof(cap));
        var movers = new SortedDictionary<int, List<(int Index, Vector3d By)>>();
        for (var column = 0; column < raises.Length; column++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            foreach (var (id, by) in raises[column].AsSpan())
            {
                if ((uint)id >= (uint)cage.Controls.Length || !by.IsFinite)
                    throw new ArgumentException("Each displacement needs an existing control and a finite vector.", nameof(raises));
                if (!movers.TryGetValue(id, out var list))
                    movers.Add(id, list = []);
                list.Add((column, by));
            }
        }

        var ready = PrepareClearance(body, cage, faces, offset, tolerance, remainingLooks, creases,
            cornerSharpness, controlError, cancellationToken, out _);
        if (ready is not { } prepared)
            return new([.. new double[raises.Length]], false, 0);
        var (work, surface) = prepared;
        try
        {
            return work.Search(surface, faces.ToArray(), movers, raises.Length, cap);
        }
        finally
        {
            remainingLooks = work.Left;
        }
    }

    private sealed record RaiseStation(double Value, FormLimitCage.FormLimitCell Cell, Vector3d Away);

    private sealed class RaiseCondition(Point3d start, (int Index, Vector3d By)[] moves, double value, Vector3d away)
    {
        internal double Value { get; set; } = value;
        internal Vector3d Away { get; set; } = away;

        internal Point3d Position(double[] amounts)
        {
            var point = start;
            foreach (var (k, by) in moves)
                point = point.Along(by, amounts[k]);
            return point;
        }

        internal bool Unreachable(double[] amounts, double cap, double floor)
        {
            var reach = 0d;
            foreach (var (_, by) in moves)
                reach += Math.Sqrt(by.LengthSquared);
            var travelled = Math.Sqrt(Position(amounts).OffsetFrom(start).LengthSquared);
            return Value + travelled + cap * reach < floor;
        }

        internal RaiseRow Linearize(double[] amounts, double target)
        {
            var lifts = new List<(int, double)>();
            var now = 0d;
            foreach (var (index, by) in moves)
            {
                var lift = by.Dot(Away);
                if (Math.Abs(lift) > 1e-4)
                {
                    lifts.Add((index, lift));
                    now += lift * amounts[index];
                }
            }
            return new(lifts.ToArray(), target - Value + now);
        }
    }

    private sealed partial class ClearanceWalk
    {
        internal FormClearanceRaises Search(FormLimitCage surface, int[] faces,
            SortedDictionary<int, List<(int Index, Vector3d By)>> movers, int count, double cap)
        {
            var shadow = Shadow(surface, faces);
            var known = new HashSet<(int Face, string Cuts)>();
            var conditions = new List<RaiseCondition>();
            var amounts = new double[count];
            var best = double.NegativeInfinity;
            var result = new FormClearanceRaises([.. amounts], false, 0);
            var missing = .1 * goal.Tolerance;
            var stalled = 0;
            while (result.Rounds < 40 && Left > _spared)
            {
                result = result with { Rounds = result.Rounds + 1 };
                var points = shadow.Points.ToArray();
                foreach (var (id, directions) in movers)
                    foreach (var (k, by) in directions)
                        points[id] = points[id].Along(by, amounts[k]);
                var low = new List<RaiseStation>();
                var (clear, _) = Examine(shadow.Moved(points), faces, true, low, out var blind);
                if (blind)
                    break;
                var worst = goal.Aim;
                foreach (var station in low)
                    worst = Math.Min(worst, station.Value);
                stalled = worst > best + .05 * (goal.Aim - best) ? 0 : stalled + 1;
                if (worst > best)
                {
                    best = worst;
                    result = result with { Raises = [.. amounts] };
                }
                if (low.Count == 0 || worst >= goal.Floor && clear)
                    return new([.. amounts], true, result.Rounds);
                if (stalled >= 8)
                    break;

                // Keep a station's original stencil across all subsequent trial moves.
                // Only the nearest target and the signed direction need a fresh query.
                low.Sort(CompareStations);
                var before = conditions.Count;
                var taken = new Dictionary<int, int>();
                var added = new List<(int, string)>();
                foreach (var station in low)
                {
                    if (conditions.Count == 4096)
                        break;
                    var cell = station.Cell;
                    var atFace = taken.GetValueOrDefault(cell.Face);
                    if (atFace == 4 || known.Contains((cell.Face, cell.Cuts)))
                        continue;
                    taken[cell.Face] = atFace + 1;
                    added.Add((cell.Face, cell.Cuts));
                    var basis = surface.Weights(cell, token);
                    var position = new Vector3d();
                    var combined = new SortedDictionary<int, Vector3d>();
                    foreach (var (id, share) in basis)
                    {
                        position = position.Add(shadow.Points[id].OffsetFrom(default).Scale(share));
                        if (movers.TryGetValue(id, out var directions))
                            foreach (var (k, by) in directions)
                                combined[k] = combined.GetValueOrDefault(k).Add(by.Scale(share));
                    }
                    var moves = new List<(int, Vector3d)>();
                    foreach (var (k, by) in combined)
                        if (Math.Sqrt(by.LengthSquared) > 1e-4)
                            moves.Add((k, by));
                    conditions.Add(new(position.AsPoint(), moves.ToArray(), station.Value, station.Away));
                }
                known.UnionWith(added);
                if (conditions.Count == before)
                    break;
                foreach (var c in conditions)
                    if (c.Unreachable(amounts, cap, goal.Floor))
                        return result;

                var change = double.PositiveInfinity;
                var rows = new RaiseRow[conditions.Count];
                for (var solve = 0; solve < 8; solve++)
                {
                    var least = goal.Aim;
                    foreach (var c in conditions)
                    {
                        if (solve > 0)
                        {
                            if (!Look())
                                return result;
                            if (target.Seen(c.Position(amounts), .02 * goal.Tolerance) is { } seen)
                            {
                                c.Value = goal.Side * seen.Distance;
                                c.Away = seen.Away.Scale(goal.Side);
                            }
                        }
                        least = Math.Min(least, c.Value);
                    }
                    if (least >= goal.Aim - missing && change < .1)
                        break;
                    for (var i = 0; i < conditions.Count; i++)
                        rows[i] = conditions[i].Linearize(amounts, goal.Aim + 2 * missing);
                    var next = LeastRaises(rows, count, cap, token);
                    change = 0;
                    for (var i = 0; i < count; i++)
                        change = Math.Max(change, Math.Abs(next[i] - amounts[i]));
                    amounts = next;
                }
            }
            return result;
        }

        private static int CompareStations(RaiseStation a, RaiseStation b)
        {
            var order = a.Value.CompareTo(b.Value);
            if (order != 0)
                return order;
            // Rust total_cmp puts negative zero first. The place key compares
            // corner IDs before half cuts, then the lower half before the upper.
            if (a.Value == 0)
            {
                order = BitConverter.DoubleToInt64Bits(a.Value).CompareTo(BitConverter.DoubleToInt64Bits(b.Value));
                if (order != 0)
                    return order;
            }
            order = a.Cell.Face.CompareTo(b.Cell.Face);
            if (order != 0)
                return order;
            var left = a.Cell.Cuts;
            var right = b.Cell.Cuts;
            for (var i = 0; i < Math.Min(left.Length, right.Length); i++)
            {
                var comparison = Rank(left[i]).CompareTo(Rank(right[i]));
                if (comparison != 0)
                    return comparison;
            }
            return left.Length.CompareTo(right.Length);

            static int Rank(char cut) => cut switch { 'u' => 4, 'U' => 5, 'v' => 6, 'V' => 7, _ => cut - '0' };
        }
    }
}
