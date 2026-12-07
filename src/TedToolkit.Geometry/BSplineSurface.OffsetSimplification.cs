// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts the polynomial simple-knot case of N_SrfRemoveAllKnots, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private const int BicubicDegree = 3;

    private BSplineSurface SimplifyBicubicFit(double tolerance)
    {
        if (HasRepeatedInterior(KnotsU) || HasRepeatedInterior(KnotsV))
            return RemoveKnots(tolerance).Surface;

        // Accumulate the removal discrepancy on each knot rectangle before merging
        // the two adjacent columns or rows of the error grid.
        var errors = new double[ControlPointCountU - BicubicDegree, ControlPointCountV - BicubicDegree];
        var scoresU = new Dictionary<double, double>();
        var scoresV = new Dictionary<double, double>();
        var current = this;
        Span<double> maxima = stackalloc double[BicubicDegree + 1];
        while (true)
        {
            var (indexU, scoreU) = current.FindBicubicRemoval(alongU: true, scoresU);
            var (indexV, scoreV) = current.FindBicubicRemoval(alongU: false, scoresV);
            if (indexU < 0 && indexV < 0)
                break;
            var alongU = scoreU < scoreV;
            var index = alongU ? indexU : indexV;
            var knots = alongU ? current.KnotsU : current.KnotsV;
            var parameter = knots[index];
            var axisScores = alongU ? scoresU : scoresV;
            var score = alongU ? scoreU : scoreV;
            var support = index - 2;
            SplineBasis.CubicSpanMaxima(knots, support, maxima);
            var budget = new BicubicRemovalBudget(errors, alongU);
            if (!budget.CanRemove(support, maxima, score, tolerance))
            {
                axisScores[parameter] = double.PositiveInfinity;
                continue;
            }
            var candidate = current.RecoverSurfaceRemoval(alongU, parameter, batch: true);
            if (candidate.Surface is not { } reduced)
            {
                axisScores[parameter] = double.PositiveInfinity;
                continue;
            }
            errors = budget.Apply(support, index - BicubicDegree, maxima, score);
            axisScores.Remove(parameter);
            current = reduced;
        }
        return current;

        static bool HasRepeatedInterior(ReadOnlySpan<double> knots)
        {
            for (var i = BicubicDegree + 1; i < knots.Length - BicubicDegree - 1; i++)
                if (knots[i] == knots[i - 1])
                    return true;
            return false;
        }
    }

    private (int Index, double Score) FindBicubicRemoval(bool alongU, Dictionary<double, double> scores)
    {
        var knots = alongU ? KnotsU : KnotsV;
        var count = alongU ? ControlPointCountU : ControlPointCountV;
        var across = alongU ? ControlPointCountV : ControlPointCountU;
        var stride = alongU ? _countV : 1;
        var crossStride = alongU ? 1 : _countV;
        var best = double.PositiveInfinity;
        var index = -1;
        for (var k = BicubicDegree + 1; k < count; k++)
        {
            var parameter = knots[k];
            scores.TryGetValue(parameter, out var score);
            if (double.IsPositiveInfinity(score))
                continue;
            var first = k - 3;
            var middle = k - 2;
            var last = k - 1;
            var leftFactor = (knots[first + 4] - knots[first]) / (parameter - knots[first]);
            var rightFactor = (knots[last + 4] - knots[last]) / (knots[last + 4] - parameter);
            var fraction = (parameter - knots[middle]) / (knots[middle + 4] - knots[middle]);
            for (var i = 0; i < across; i++)
            {
                var start = i * crossStride;
                var a = _controlPoints[start + (first - 1) * stride];
                var b = _controlPoints[start + first * stride];
                var c = _controlPoints[start + last * stride];
                var d = _controlPoints[start + (last + 1) * stride];
                var left = a.Along(b.OffsetFrom(a), leftFactor);
                var right = d.Along(c.OffsetFrom(d), rightFactor);
                var reinserted = left.Along(right.OffsetFrom(left), fraction);
                var residual = _controlPoints[start + middle * stride].OffsetFrom(reinserted).Length;
                score = Math.Max(score, double.IsFinite(residual) ? residual : double.PositiveInfinity);
            }
            scores[parameter] = score;
            if (score < best)
            {
                best = score;
                index = k;
            }
        }
        return (index, best);
    }

    private readonly struct BicubicRemovalBudget(double[,] errors, bool alongU)
    {
        private int Count => errors.GetLength(alongU ? 0 : 1);
        private int Across => errors.GetLength(alongU ? 1 : 0);

        public bool CanRemove(int first, ReadOnlySpan<double> maxima, double residual, double tolerance)
        {
            for (var k = 0; k < maxima.Length; k++)
            {
                var axis = first + k - BicubicDegree;
                if (axis < 0 || axis >= Count)
                    continue;
                var delta = maxima[k] * residual;
                for (var i = 0; i < Across; i++)
                    if (Get(axis, i) + delta > tolerance)
                        return false;
            }
            return true;
        }

        public double[,] Apply(int first, int knotIndex, ReadOnlySpan<double> maxima, double residual)
        {
            var result = alongU ? new double[Count - 1, Across] : new double[Across, Count - 1];
            for (var axis = 0; axis < Count - 1; axis++)
                for (var i = 0; i < Across; i++)
                {
                    var source = axis < knotIndex ? axis : axis + 1;
                    var error = Updated(source, i, first, maxima, residual);
                    if (axis == knotIndex - 1)
                        error = Math.Max(error, Updated(knotIndex, i, first, maxima, residual));
                    if (alongU)
                        result[axis, i] = error;
                    else
                        result[i, axis] = error;
                }
            return result;
        }

        private double Updated(int axis, int cross, int first, ReadOnlySpan<double> maxima, double residual)
        {
            var local = axis + BicubicDegree - first;
            return Get(axis, cross) + ((uint)local < (uint)maxima.Length ? maxima[local] * residual : 0);
        }

        private double Get(int axis, int cross) => alongU ? errors[axis, cross] : errors[cross, axis];
    }
}
