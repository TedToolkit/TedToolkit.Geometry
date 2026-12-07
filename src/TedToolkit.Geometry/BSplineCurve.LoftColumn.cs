// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts unify_curves and unify_column in solidcore/src/sweep/loft_sections/runs.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Gives corresponding loft section curves one degree and one knot vector on [0, 1].</summary>
    /// <param name="curves">Continuous clamped splines in section order, of degree at most 25.</param>
    /// <param name="cancellationToken">Cancels knot matching, retiming or refinement.</param>
    /// <returns>The compatible curves in their original order.</returns>
    /// <remarks>Nearby interior knots from different curves may share their mean. Each affected Bézier
    /// span is affinely retimed as a unit, preserving its geometric trace. Redundant knots are
    /// removed only within a roundoff-sized deviation bound. Separate knots on one input stay distinct
    /// during matching.</remarks>
    /// <exception cref="ArgumentException">A curve is null, exceeds the supported size, or has invalid loft knots.</exception>
    /// <exception cref="ArithmeticException">The common basis cannot be represented within the available precision.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static BSplineCurve[] UnifyLoftCurveColumn(ReadOnlySpan<BSplineCurve> curves, CancellationToken cancellationToken = default) =>
        UnifyLoftCurveColumn(curves, simplifyJoinedColumn: false, cancellationToken);

    internal static BSplineCurve[] UnifyLoftCurveColumn(ReadOnlySpan<BSplineCurve> curves, bool simplifyJoinedColumn,
        CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (curves.IsEmpty)
            return [];

        var normalized = new BSplineCurve[curves.Length];
        var degree = 1;
        for (var i = 0; i < curves.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            normalized[i] = NormalizeLoftRunPiece(curves[i], nameof(curves));
            degree = Math.Max(degree, normalized[i].Degree);
        }
        if (!simplifyJoinedColumn && normalized.All(curve => curve.Degree == degree && curve.Knots.SequenceEqual(normalized[0].Knots)))
            return normalized;

        var breaks = new double[curves.Length][];
        var shortest = double.PositiveInfinity;
        for (var i = 0; i < normalized.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            breaks[i] = ReadLoftColumnBreaks(normalized[i]);
            shortest = Math.Min(shortest, MeasureLoftColumnCurve(normalized[i], breaks[i], cancellationToken));
        }
        const double jointGap = 1e-6;
        var near = shortest > 0 && double.IsFinite(shortest) ? Math.Max(jointGap, jointGap * degree / shortest) : jointGap;
        ShareLoftColumnBreaks(breaks, near, cancellationToken);
        for (var i = 0; i < normalized.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            normalized[i] = normalized[i].ElevateDegree(degree).RetimeLoftSpans(breaks[i], cancellationToken);
        }
        return AlignKnotVectors(normalized, degree, rational: false, tolerance: 0);
    }

    internal static BSplineCurve NormalizeLoftRunPiece(BSplineCurve? curve, string argumentName)
    {
        if (curve is null || !curve.IsClamped || curve.Degree > 25 || curve.ControlPoints.Length > 100_000)
            throw new ArgumentException("A loft run requires clamped B-splines of supported size.", argumentName);
        var interior = curve.Knots[(curve.Degree + 1)..curve.ControlPoints.Length];
        for (var k = curve.Degree; k < interior.Length; k++)
            if (interior[k] == interior[k - curve.Degree])
                throw new ArgumentException("A loft run cannot contain an interior break.", argumentName);
        return curve.Reparameterize(new(0, 1));
    }

    internal double MeasureLoftRunLength(CancellationToken token) =>
        MeasureLoftColumnCurve(this, ReadLoftColumnBreaks(this), token);

    private static double[] ReadLoftColumnBreaks(BSplineCurve curve)
    {
        var breaks = new List<double>();
        for (var i = curve.Degree + 1; i < curve._controlPoints.Length; i++)
            if (curve._knots[i] > curve._knots[i - 1])
                breaks.Add(curve._knots[i]);
        return [.. breaks];
    }

    private static double MeasureLoftColumnCurve(BSplineCurve curve, double[] breaks, CancellationToken token)
    {
        var length = 0d;
        var start = 0d;
        for (var i = 0; i <= breaks.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var end = i < breaks.Length ? breaks[i] : 1;
            foreach (var node in GaussLegendreRule.GetNodes(8))
            {
                var sample = node.MapTo(start, end);
                var speed = curve.EvaluateWithDerivative(sample.Location).Derivative.Length;
                if (double.IsFinite(speed))
                    length += sample.Weight * speed;
            }
            start = end;
        }
        return length;
    }

    private static void ShareLoftColumnBreaks(double[][] breaks, double near, CancellationToken token)
    {
        var ordered = new (double Value, int Curve, int Knot)[breaks.Sum(values => values.Length)];
        var claimed = new int[breaks.Length];
        for (var pass = 0; pass < 16; pass++)
        {
            token.ThrowIfCancellationRequested();
            var next = 0;
            for (var i = 0; i < breaks.Length; i++)
            for (var j = 0; j < breaks[i].Length; j++)
                ordered[next++] = (breaks[i][j], i, j);
            Array.Sort(ordered, static (a, b) => a.Value == b.Value ? a.Curve.CompareTo(b.Curve) : a.Value.CompareTo(b.Value));
            Array.Clear(claimed);
            var changed = false;
            for (var first = 0; first < ordered.Length;)
            {
                var group = first + 1;
                var head = ordered[first];
                claimed[head.Curve] = group;
                var sum = head.Value;
                var end = first + 1;
                while (end < ordered.Length)
                {
                    var entry = ordered[end];
                    if (entry.Value - head.Value > near || claimed[entry.Curve] == group)
                        break;
                    claimed[entry.Curve] = group;
                    sum += entry.Value;
                    end++;
                }
                if (end > first + 1 && ordered[end - 1].Value != head.Value)
                {
                    var mean = sum / (end - first);
                    for (var i = first; i < end; i++)
                    {
                        var entry = ordered[i];
                        changed |= mean != entry.Value;
                        breaks[entry.Curve][entry.Knot] = mean;
                    }
                }
                first = end;
            }
            if (!changed)
                return;
        }
    }

    private BSplineCurve RetimeLoftSpans(double[] breaks, CancellationToken token)
    {
        if (breaks.Length == 0)
            return this;
        var refined = RefinePointQuerySpans(new(0, 1));
        var knots = refined._knots.ToArray();
        var previous = 0d;
        for (var i = 0; i < breaks.Length; i++)
        {
            var next = breaks[i];
            if (!(previous < next && next < 1))
                throw new ArithmeticException("Shared loft knots must be strictly ordered inside the unit domain.");
            knots.AsSpan(Degree + 1 + i * Degree, Degree).Fill(next);
            previous = next;
        }
        var source = FromControlNet(Degree, refined._controlPoints, knots, refined._weights);
        var current = source;
        var size = 1d;
        foreach (var control in source.ControlPoints)
            size = Math.Max(size, control.MaximumMagnitude);
        var rounding = size * (128 * (Math.BitIncrement(1d) - 1));
        foreach (var knot in breaks)
        {
            token.ThrowIfCancellationRequested();
            while (true)
            {
                var (candidate, removed) = current.RemoveKnot(knot, rounding);
                if (removed == 0 || !source.FitsSplineDeviation(candidate, rounding))
                    break;
                current = candidate;
            }
        }
        return current;
    }
}
