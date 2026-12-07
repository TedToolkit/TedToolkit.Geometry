// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the sample-wise error bounds in N_FitRemoveKnots and N_FitRemoveKnotsAndDerivs, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    private BSplineCurve RemoveApproximationKnots(ReadOnlySpan<double> sites, Span<double> errors, double tolerance,
        int startOrder, int endOrder, bool protectBothEnds = false)
    {
        var current = this;
        var firstProtected = protectBothEnds ? Math.Max(1, startOrder) : startOrder;
        var lastProtected = protectBothEnds ? Math.Max(1, endOrder) : endOrder;
        var bestErrors = new double[errors.Length];
        var candidateErrors = new double[errors.Length];
        var controls = new RemovalControl[_controlPoints.Length];
        var scratch = new RemovalControl[Degree + 2];
        var rejected = new HashSet<double>();
        var rejectedThisPass = new List<(double Knot, double Residual)>();
        while (current._controlPoints.Length > Degree + 1 &&
            current._controlPoints.Length > 2 + startOrder + endOrder)
        {
            rejectedThisPass.Clear();
            var highestControl = current._controlPoints.Length - 1;
            for (var i = 0; i <= highestControl; i++)
            {
                var point = current._controlPoints[i];
                controls[i] = new(new(point.X, point.Y, point.Z), 0, i);
            }
            var bestResidual = double.PositiveInfinity;
            var bestKnot = double.NaN;
            for (var span = Degree + 1; span <= highestControl; span++)
            {
                var first = span;
                var knot = current._knots[span];
                while (span < highestControl && current._knots[span + 1] == knot)
                    span++;
                if (span <= Degree + firstProtected || span > highestControl - lastProtected || rejected.Contains(knot))
                    continue;

                var multiplicity = span - first + 1;
                var residual = current.ApproximationRemovalResidual(span, multiplicity, controls, scratch);
                if (!(residual < bestResidual))
                    continue;
                if (!current.AccumulateApproximationRemovalError(span, multiplicity, residual, sites, errors, candidateErrors, tolerance))
                {
                    rejectedThisPass.Add((knot, residual));
                    continue;
                }
                bestKnot = knot;
                bestResidual = residual;
                (bestErrors, candidateErrors) = (candidateErrors, bestErrors);
                if (bestResidual == 0)
                    break;
            }
            if (double.IsNaN(bestKnot))
                break;
            foreach (var (knot, residual) in rejectedThisPass)
                if (residual < bestResidual || (residual == bestResidual && knot < bestKnot))
                    rejected.Add(knot);
            var (best, removed) = current.RemoveKnotCore(bestKnot, double.MaxValue, 1, batch: true, out _);
            if (removed == 0)
            {
                rejected.Add(bestKnot);
                continue;
            }
            bestErrors.AsSpan().CopyTo(errors);
            current = best;
        }
        return current;
    }

    private double ApproximationRemovalResidual(int span, int multiplicity, ReadOnlySpan<RemovalControl> controls,
        Span<RemovalControl> scratch)
    {
        var first = span - Degree;
        var last = span - multiplicity;
        var knot = _knots[span];
        var (left, right, _, _) = SplineControlNet.RecoverKnotRemovalSides<RemovalControl>(
            _knots, Degree, controls[(first - 1)..], scratch, first, last, 0, knot, RemovalControl.Recover);
        var fromLeft = scratch[left - first];
        var fromRight = scratch[right - first + 2];
        if (right < left)
            return fromLeft.DistanceTo(fromRight);
        var fraction = (knot - _knots[left]) / (_knots[left + Degree + 1] - _knots[left]);
        return controls[left].DistanceTo(RemovalControl.Combine(fromRight, fromLeft, fraction));
    }

    private bool AccumulateApproximationRemovalError(int span, int multiplicity, double residual, ReadOnlySpan<double> sites,
        ReadOnlySpan<double> errors, Span<double> result, double tolerance)
    {
        errors.CopyTo(result);
        var odd = (Degree + multiplicity) % 2 != 0;
        var middle = span - (Degree + multiplicity + 1) / 2;
        var left = 1d;
        var right = 0d;
        if (odd)
        {
            var knot = _knots[span];
            var a = (knot - _knots[middle]) / (_knots[middle + Degree + 1] - _knots[middle]);
            var b = (knot - _knots[middle + 1]) / (_knots[middle + Degree + 2] - _knots[middle + 1]);
            var blend = a / (a + b);
            left = blend * a;
            right = (1 - blend) * (1 - b);
        }

        Span<double> basis = Degree < 64 ? stackalloc double[Degree + 1] : new double[Degree + 1];
        var supportStart = _knots[middle];
        var supportEnd = _knots[middle + Degree + (odd ? 2 : 1)];
        var start = sites.BinarySearch(supportStart);
        start = Math.Max(1, start >= 0 ? start : ~start);
        for (var i = start; i < sites.Length - 1 && sites[i] < supportEnd; i++)
        {
            var first = SplineBasis.Evaluate(_knots, sites[i], basis, [], SplineKnotSide.Left);
            var index = middle - first;
            var weight = left * ((uint)index < (uint)basis.Length ? basis[index] : 0);
            if (odd && (uint)(index + 1) < (uint)basis.Length)
                weight -= right * basis[index + 1];
            var error = errors[i] + Math.Abs(weight) * residual;
            if (!(error <= tolerance))
                return false;
            result[i] = error;
        }
        return true;
    }
}
