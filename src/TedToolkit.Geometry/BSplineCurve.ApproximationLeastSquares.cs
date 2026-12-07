// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_FitCalcKnotVectorCrvApprox, N_FitCalcKnotsEndDerivs, and N_FitCrvApproxDerivs in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    internal static double[] ApproximationKnots(ReadOnlySpan<double> sites, int count, int degree,
        int startOrder = 0, int endOrder = 0)
    {
        var knots = new double[count + degree + 1];
        knots.AsSpan(0, degree + 1).Fill(sites[0]);
        knots.AsSpan(count).Fill(sites[^1]);
        if (count == degree + 1)
            return knots;

        var clusters = new double[count - startOrder - endOrder];
        var clusterSize = sites.Length / (double)clusters.Length;
        var upperBound = -1d;
        var first = 0;
        for (var i = 0; i < clusters.Length; i++)
        {
            upperBound += clusterSize;
            var last = (int)(upperBound + .5);
            clusters[i] = SplineKnots.Average(sites[first..(last + 1)]);
            first = last + 1;
        }
        for (var i = degree + 1; i < count; i++)
        {
            var window = i - degree - startOrder;
            knots[i] = SplineKnots.Average(clusters.AsSpan(Math.Max(0, window),
                Math.Min(clusters.Length, window + degree) - Math.Max(0, window)));
        }
        return knots;
    }

    private static BSplineCurve? SolveApproximation(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> sites,
        int degree, ReadOnlySpan<double> knots, ReadOnlySpan<Vector3d> start, ReadOnlySpan<Vector3d> end)
    {
        var count = knots.Length - degree - 1;
        var firstFree = 1 + start.Length;
        var endFree = count - 1 - end.Length;
        var freeCount = endFree - firstFree;
        if (freeCount < 0 || count > points.Length)
            return null;

        var origin = points[0];
        var scale = 0d;
        foreach (var point in points)
            scale = Math.Max(scale, point.OffsetFrom(origin).MaximumMagnitude);
        foreach (var derivative in start)
            scale = Math.Max(scale, derivative.MaximumMagnitude);
        foreach (var derivative in end)
            scale = Math.Max(scale, derivative.MaximumMagnitude);
        if (!double.IsFinite(scale))
            return null;
        if (scale == 0)
            scale = 1;

        var offsets = new Vector3d[count];
        offsets[^1] = points[^1].OffsetFrom(origin).Divide(scale);
        if (!ApplyApproximationEndDerivatives(offsets, knots, degree, start, scale, atStart: true) ||
            !ApplyApproximationEndDerivatives(offsets, knots, degree, end, scale, atStart: false))
            return null;

        if (freeCount > 0)
        {
            var matrix = new RefitNormalEquations(freeCount, Math.Min(degree, freeCount - 1));
            var rhsX = matrix.RightHandSide;
            var rhsY = new double[freeCount];
            var rhsZ = new double[freeCount];
            Span<double> basis = degree < 64 ? stackalloc double[degree + 1] : new double[degree + 1];
            for (var i = 1; i < points.Length - 1; i++)
            {
                var first = SplineBasis.Evaluate(knots, sites[i], basis, [], SplineKnotSide.Left);
                var lower = Math.Max(first, firstFree);
                var upper = Math.Min(first + degree + 1, endFree);
                var residual = points[i].OffsetFrom(origin).Divide(scale);
                for (var j = first; j <= first + degree; j++)
                    if (j < firstFree || j >= endFree)
                        residual = residual.Subtract(offsets[j].Scale(basis[j - first]));
                for (var j = lower; j < upper; j++)
                {
                    var value = basis[j - first];
                    var row = j - firstFree;
                    rhsX[row] += value * residual.X;
                    rhsY[row] += value * residual.Y;
                    rhsZ[row] += value * residual.Z;
                    for (var k = lower; k <= j; k++)
                        matrix.Add(row, k - firstFree, value * basis[k - first]);
                }
            }
            if (!matrix.TrySolve(stabilize: false) || !matrix.SolveFactored(rhsY) || !matrix.SolveFactored(rhsZ))
                return null;
            for (var i = 0; i < freeCount; i++)
                offsets[firstFree + i] = new(rhsX[i], rhsY[i], rhsZ[i]);
        }

        var controls = new Point3d[count];
        controls[0] = points[0];
        controls[^1] = points[^1];
        for (var i = 1; i < count - 1; i++)
        {
            controls[i] = origin.Along(offsets[i], scale);
            if (!controls[i].IsFinite)
                return null;
        }
        return new(degree, controls, knots);
    }

    private static bool ApplyApproximationEndDerivatives(Span<Vector3d> controls, ReadOnlySpan<double> knots,
        int degree, ReadOnlySpan<Vector3d> derivatives, double scale, bool atStart)
    {
        if (derivatives.IsEmpty)
            return true;
        Span<double> scratch = derivatives.Length < 64 ? stackalloc double[derivatives.Length + 1] : new double[derivatives.Length + 1];
        for (var order = 1; order <= derivatives.Length; order++)
        {
            var first = atStart ? 0 : controls.Length - 1 - order;
            var unknown = atStart ? order : 0;
            var coefficients = scratch[..(order + 1)];
            GetEndDerivativeCoefficients(knots, degree, order, first, coefficients);
            var diagonal = coefficients[unknown];
            if (diagonal == 0 || !double.IsFinite(diagonal))
                return false;
            var offset = derivatives[order - 1].Divide(scale).Divide(diagonal);
            for (var j = 0; j < coefficients.Length; j++)
                if (j != unknown)
                    offset = offset.Subtract(controls[first + j].Scale(coefficients[j] / diagonal));
            if (!offset.IsFinite)
                return false;
            controls[first + unknown] = offset;
        }
        return true;
    }
}
