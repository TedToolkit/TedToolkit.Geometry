// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's nurbs/srf_rebuild.rs::held_row, rounded_slots, knots_onto and knots_match.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Refines a boundary control row exactly when a proposed refit space can hold it.</summary>
    /// <param name="side">One side of this surface. The row runs along the varying parameter.</param>
    /// <param name="degree">The positive target degree along the boundary.</param>
    /// <param name="knots">The full clamped knot vector planned along the boundary.</param>
    /// <returns>The boundary in the requested space, or null when the domain, degree or knot multiplicities
    /// cannot preserve it. Install the returned curve's knots together with its controls.</returns>
    /// <remarks>Exact interior knot matches take priority. A knot placed within eight machine epsilons times
    /// the largest absolute endpoint or domain width may take a nearby slot in order, retaining its original
    /// value. Both surface axes must be clamped. A minimum or maximum U side runs in increasing V.</remarks>
    /// <exception cref="ArgumentException">The source is rational or unclamped, or the side, degree or knots are invalid.</exception>
    /// <exception cref="ArithmeticException">The elevated or refined row exceeds the finite range.</exception>
    public BSplineCurve? GetHeldBoundary(SurfaceBoundarySides side, int degree, ReadOnlySpan<double> knots)
    {
        var row = new BoundaryControlRow(this, side);
        RequirePolynomialDeviationSurface();
        if (degree < 1 || knots.Length < 2L * (degree + 1L))
            throw new ArgumentOutOfRangeException(nameof(degree));
        SplineBasis.ValidateKnots(knots, degree, knots.Length - degree - 1, nameof(knots));
        if (degree < row.Degree || row.Knots[0] != knots[0] || row.Knots[^1] != knots[^1])
            return null;

        var insertions = BoundaryInsertions(row, degree, knots);
        if (insertions is null)
            return null;

        // The surface degree editor works one curve at a time. Run the same operations on the
        // requested row alone, after containment has been decided without raising the net.
        ArgumentOutOfRangeException.ThrowIfGreaterThan(degree, MaximumDeviationDegree);
        var controls = new Point3d[row.Count];
        for (var i = 0; i < controls.Length; i++)
            controls[i] = row.Point(i);
        var curve = BSplineCurve.FromControlNet(row.Degree, controls, row.Knots);
        return curve.ElevateDegree(degree).InsertKnots(insertions);
    }

    private readonly record struct BoundaryKnotRun(double Value, int Count);

    private static List<BoundaryKnotRun> BoundaryRuns(ReadOnlySpan<double> knots, int degree, int raise = 0)
    {
        var runs = new List<BoundaryKnotRun>();
        var limit = knots.Length - degree - 1;
        for (var i = degree + 1; i < limit;)
        {
            var start = i++;
            while (i < limit && knots[i] == knots[start])
                i++;
            runs.Add(new(knots[start], i - start + raise));
        }
        return runs;
    }

    private static double[]? BoundaryInsertions(BoundaryControlRow row, int degree, ReadOnlySpan<double> knots)
    {
        var source = BoundaryRuns(row.Knots, row.Degree, degree - row.Degree);
        var target = BoundaryRuns(knots, degree);
        if (source.Count > target.Count)
            return null;
        var matched = new BoundaryKnotRun?[target.Count];
        var rounded = new List<BoundaryKnotRun>();
        var slot = 0;
        foreach (var knot in source)
        {
            while (slot < target.Count && target[slot].Value < knot.Value)
                slot++;
            if (slot < target.Count && target[slot].Value == knot.Value)
            {
                if (target[slot].Count < knot.Count)
                    return null;
                matched[slot] = knot;
            }
            else
                rounded.Add(knot);
        }

        if (rounded.Count > 0 && !PlaceRoundedKnots(target, matched, rounded, knots[0], knots[^1]))
            return null;

        var insertions = new List<double>();
        var previous = knots[0];
        for (var i = 0; i < target.Count; i++)
        {
            var value = matched[i]?.Value ?? target[i].Value;
            if (!(value > previous))
                return null;
            previous = value;
            for (var j = matched[i]?.Count ?? 0; j < target[i].Count; j++)
                insertions.Add(value);
        }
        return insertions.ToArray();
    }

    private sealed record KnotPlacement(int Slot, KnotPlacement? Previous);

    private static bool PlaceRoundedKnots(List<BoundaryKnotRun> target, BoundaryKnotRun?[] matched,
        List<BoundaryKnotRun> rounded, double start, double end)
    {
        const double epsilon = 2.220446049250313e-16;
        var slack = 8 * epsilon * Math.Max(end - start, Math.Max(Math.Abs(start), Math.Abs(end)));
        // Two paths with the same count and last choice have the same predecessor value.
        // Visit counts in order, with an unused slot first, as in rounded_slots.
        var paths = new SortedDictionary<(int Count, bool Took), KnotPlacement?> { [(0, false)] = null };
        for (var i = 0; i < target.Count; i++)
        {
            var next = new SortedDictionary<(int Count, bool Took), KnotPlacement?>();
            var slot = target[i];
            foreach (var (state, path) in paths)
            {
                var j = state.Count;
                var prior = state.Took ? rounded[j - 1].Value : i == 0 ? start : target[i - 1].Value;
                if (slot.Value > prior && CanFinish(j))
                    next.TryAdd((j, false), path);
                if (j < rounded.Count && matched[i] is null && rounded[j].Value > prior &&
                    Math.Abs(rounded[j].Value - slot.Value) <= slack && rounded[j].Count <= slot.Count && CanFinish(j + 1))
                    next.TryAdd((j + 1, true), new(i, path));
            }
            if (next.Count == 0)
                return false;
            paths = next;

            bool CanFinish(int count) => count == rounded.Count || i + 1 < target.Count &&
                target[i + 1].Value - rounded[count].Value <= slack;
        }

        if (!paths.TryGetValue((rounded.Count, false), out var placement) &&
            !paths.TryGetValue((rounded.Count, true), out placement))
            return false;
        for (var i = rounded.Count - 1; i >= 0; i--)
        {
            matched[placement!.Slot] = rounded[i];
            placement = placement.Previous;
        }
        return true;
    }

    // surface_cvs/edit.rs::share_knots carries a group's leader directly onto each member.
    // A held member must already equal the carried vector. Only an odd cycle uses the
    // parameter tolerance to compare the leader against its own reversal.
    internal static double[]? CarryBoundaryKnots(ReadOnlySpan<double> source, ReadOnlySpan<double> target, bool reversed)
    {
        if (source.Length != target.Length || source.Length < 2 || !(source[^1] > source[0] && target[^1] > target[0]))
            throw new ArgumentException("The two knot vectors need equal lengths and increasing domains.");
        if (!reversed && source[0] == target[0] && source[^1] == target[^1])
            return source.ToArray();

        var span = source[^1] - source[0];
        var width = target[^1] - target[0];
        var carried = new double[source.Length];
        for (var i = 0; i < source.Length; i++)
        {
            var at = reversed ? source.Length - 1 - i : i;
            var value = source[at];
            var distance = reversed ? source[^1] - value : value - source[0];
            carried[i] = value == source[0] ? (reversed ? target[^1] : target[0]) :
                value == source[^1] ? (reversed ? target[0] : target[^1]) : target[0] + width * (distance / span);
            if (!double.IsFinite(carried[i]))
                return null;
            if (i > 0)
            {
                var prior = source[reversed ? at + 1 : at - 1];
                if ((prior != value && !(carried[i] > carried[i - 1])) || (prior == value && carried[i] != carried[i - 1]))
                    return null;
            }
        }
        return carried;
    }

    internal static bool BoundaryKnotsMatch(ReadOnlySpan<double> first, ReadOnlySpan<double> second, bool reversed)
    {
        var carried = CarryBoundaryKnots(second, first, reversed);
        if (carried is null)
            return false;
        var tolerance = ControlSeamParameterTolerance * (first[^1] - first[0]);
        for (var i = 0; i < first.Length; i++)
            if (Math.Abs(first[i] - carried[i]) > tolerance)
                return false;
        return true;
    }
}
