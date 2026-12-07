// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_CrvsMakeCompatibleKnotTol and N_GetCompatibleKnotVectorToTol, USD BRep v1.0.2. See NOTICE.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Gives the curves a common clamped knot vector, degree, and rational form.</summary>
    /// <param name="curves">At least two curves in the desired output order.</param>
    /// <param name="knotTolerance">
    /// A finite, nonnegative distance in the common parameter domain. Nearby knots from different
    /// curves may move to their average when their separation is strictly below this distance.
    /// Zero merges only equal knots. Null uses one thousandth of the common domain width, with a minimum of 1e-8.
    /// </param>
    /// <returns>
    /// The compatible curves in input order. The source curves remain unchanged.
    /// A common active domain is retained. Different active domains are affinely mapped to [0, 1].
    /// </returns>
    /// <remarks>
    /// The common degree is the highest input degree. If any input is rational, the result uses weights
    /// for each curve. With zero tolerance, degree elevation and refinement preserve the curve's shape
    /// and apply only the documented change of parameter domain. Snapping can change the shape.
    /// </remarks>
    /// <exception cref="ArgumentException">The input contains fewer than two curves or contains a null curve.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or nonfinite.</exception>
    /// <exception cref="ArithmeticException">A result cannot be represented with finite controls and distinct knot groups.</exception>
    public static BSplineCurve[] MakeCompatible(ReadOnlySpan<BSplineCurve> curves, double? knotTolerance = 1e-8)
    {
        if (curves.Length < 2)
            throw new ArgumentException("Provide at least two curves.", nameof(curves));
        if (knotTolerance is double tolerance && (!double.IsFinite(tolerance) || tolerance < 0))
            throw new ArgumentOutOfRangeException(nameof(knotTolerance));

        var first = curves[0] ?? throw new ArgumentException("Every curve must be non-null.", nameof(curves));
        var start = first.DomainStart;
        var end = first.DomainEnd;
        var normalize = false;
        var degree = first.Degree;
        var rational = false;
        foreach (var curve in curves)
        {
            if (curve is null)
                throw new ArgumentException("Every curve must be non-null.", nameof(curves));
            normalize |= curve.DomainStart != start || curve.DomainEnd != end;
            degree = Math.Max(degree, curve.Degree);
            rational |= curve._weights.Length != 0;
        }

        var prepared = new BSplineCurve[curves.Length];
        for (var i = 0; i < curves.Length; i++)
        {
            var curve = curves[i].ClampEndpoint(atStart: true).ClampEndpoint(atStart: false);
            if (normalize)
                curve = curve.Reparameterize(new(0, 1));
            prepared[i] = curve.ElevateDegree(degree);
        }

        var domainWidth = prepared[0].DomainEnd - prepared[0].DomainStart;
        return AlignKnotVectors(prepared, degree, rational, knotTolerance ?? Math.Max(1e-8, domainWidth / 1000));
    }

    private static BSplineCurve[] AlignKnotVectors(BSplineCurve[] curves, int degree, bool rational, double tolerance)
    {
        var (knots, edits) = PlanKnotAlignment(curves, degree, tolerance);
        for (var i = 0; i < curves.Length; i++)
            curves[i] = curves[i].ApplyKnotAlignment(edits[i], knots, rational, nameof(curves));
        return curves;
    }

    internal static (double[] Knots, KnotAlignment[] Edits) PlanKnotAlignment(BSplineCurve[] curves, int degree, double tolerance)
    {
        var queue = new PriorityQueue<(int Curve, int Index), (double Value, int Curve)>();
        var edits = new KnotAlignment[curves.Length];
        for (var i = 0; i < curves.Length; i++)
        {
            edits[i] = new();
            var knots = curves[i]._knots;
            var first = degree + 1;
            if (first < knots.Length - degree - 1)
                queue.Enqueue((i, first), (knots[first], i));
        }

        var common = new List<double>(curves[0]._knots.Length);
        AppendCopies(common, curves[0].DomainStart, degree + 1);
        var runs = new (int First, int Count)[curves.Length];
        var matchedKnots = new double[curves.Length];
        while (queue.TryPeek(out _, out var head))
        {
            Array.Clear(runs);
            var minimum = head.Value;
            var limit = tolerance;
            var contributors = 0;
            var multiplicity = 0;
            while (queue.TryPeek(out var cursor, out var candidate) &&
                   (candidate.Value == minimum || candidate.Value - minimum < limit))
            {
                queue.Dequeue();
                var knots = curves[cursor.Curve]._knots;
                var end = cursor.Index + 1;
                while (knots[end] == candidate.Value)
                    end++;

                var count = end - cursor.Index;
                runs[cursor.Curve] = (cursor.Index, count);
                multiplicity = Math.Max(multiplicity, count);
                matchedKnots[contributors++] = candidate.Value;
                if (end < knots.Length - degree - 1)
                {
                    // A group cannot consume two distinct knots from the same curve.
                    // Keep the upstream gap guard at the first knot of the group.
                    var gap = knots[end] - minimum;
                    limit = Math.Min(limit, contributors == 1 ? 0.99999 * gap : gap);
                    queue.Enqueue((cursor.Curve, end), (knots[end], cursor.Curve));
                }
            }

            var knot = SplineKnots.Average(matchedKnots.AsSpan(0, contributors));
            AppendCopies(common, knot, multiplicity);
            for (var i = 0; i < curves.Length; i++)
            {
                var (first, count) = runs[i];
                var edit = edits[i];
                if (count > 0 && curves[i]._knots[first] != knot)
                {
                    edit.Snapped ??= (double[])curves[i]._knots.Clone();
                    edit.Snapped.AsSpan(first, count).Fill(knot);
                }
                var missing = multiplicity - count;
                if (missing > 0 && multiplicity == degree + 1)
                {
                    edit.Breaks.Add(knot);
                    missing--;
                }
                AppendCopies(edit.Insertions, knot, missing);
            }
        }
        AppendCopies(common, curves[0].DomainEnd, degree + 1);

        return (common.ToArray(), edits);
    }

    internal BSplineCurve ApplyKnotAlignment(KnotAlignment edit, double[] commonKnots, bool rational, string argumentName)
    {
        var curve = this;
        if (edit.Snapped is not null)
            curve = FromControlNet(Degree, _controlPoints, edit.Snapped, _weights);
        if (edit.Insertions.Count > 0)
            curve = curve.InsertSortedKnots(CollectionsMarshal.AsSpan(edit.Insertions), argumentName);
        if (edit.Breaks.Count > 0)
            curve = curve.DuplicateJointControls(edit.Breaks, commonKnots);
        if (rational && curve._weights.Length == 0)
        {
            var weights = new double[curve._controlPoints.Length];
            Array.Fill(weights, 1);
            curve = FromControlNet(Degree, curve._controlPoints, commonKnots, weights);
        }
        return curve;
    }

    private BSplineCurve DuplicateJointControls(List<double> breaks, double[] commonKnots)
    {
        var points = new Point3d[_controlPoints.Length + breaks.Count];
        var weights = _weights.Length == 0 ? [] : new double[points.Length];
        var start = 0;
        var offset = 0;
        foreach (var knot in breaks)
        {
            // An interior knot of multiplicity Degree shares one control between adjacent pieces.
            // A full break duplicates that point and its weight, preserving both pieces.
            var joint = SplineBasis.FindSpan(_knots, Degree, knot) - Degree;
            var count = joint - start + 1;
            _controlPoints.AsSpan(start, count).CopyTo(points.AsSpan(start + offset));
            if (weights.Length != 0)
                _weights.AsSpan(start, count).CopyTo(weights.AsSpan(start + offset));
            start = joint;
            offset++;
        }
        _controlPoints.AsSpan(start).CopyTo(points.AsSpan(start + offset));
        if (weights.Length != 0)
            _weights.AsSpan(start).CopyTo(weights.AsSpan(start + offset));
        return FromControlNet(Degree, points, commonKnots, weights);
    }

    private static void AppendCopies(List<double> knots, double value, int count)
    {
        for (var i = 0; i < count; i++)
            knots.Add(value);
    }

    internal sealed class KnotAlignment
    {
        public double[]? Snapped { get; set; }
        public List<double> Insertions { get; } = [];
        public List<double> Breaks { get; } = [];
    }
}
