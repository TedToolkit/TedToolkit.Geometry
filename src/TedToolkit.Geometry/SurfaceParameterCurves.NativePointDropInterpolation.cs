// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Ports the prescribed-parameter cubic interpolation in nurbs/crv_fit/p1.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceParameterCurves
{
    // SolidCore nurbs/crv_fit/p1.rs: interp_knot_vector and interp_given_params.
    // The caller supplies the increasing edge clock and the continuously lifted UV samples.
    internal static BSplineCurve2d? InterpolateNativePointDrop(
        ReadOnlySpan<Point2d> points, ReadOnlySpan<double> parameters)
    {
        if (points.IsEmpty)
            return null;
        if (points.Length == 1)
            return new(1, [points[0], points[0]], [0, 0, 1, 1]);
        if (points.Length == 2)
            return new(1, points, [parameters[0], parameters[0], parameters[1], parameters[1]]);

        var count = points.Length;
        var degree = Math.Min(count - 1, 3);
        var knots = new double[count + degree + 1];
        knots.AsSpan(0, degree + 1).Fill(parameters[0]);
        knots.AsSpan(count).Fill(parameters[^1]);
        for (var i = 1; i < count - degree; i++)
        {
            var sum = 0d;
            for (var j = i; j < i + degree; j++)
                sum += parameters[j];
            knots[i + degree] = sum / degree;
        }

        var halfBand = 2 * degree <= count - 1 ? degree : degree - 1;
        var coefficients = new double[count, 2 * halfBand + 1];
        ref double Entry(int row, int control) => ref coefficients[row, halfBand + control - row];

        Entry(0, 0) = 1;
        Entry(count - 1, count - 1) = 1;
        Span<double> basis = stackalloc double[degree + 1];
        for (var row = 1; row < count - 1; row++)
        {
            var parameter = parameters[row];
            var span = SplineBasis.FindSpan(knots, degree, parameter, SplineKnotSide.Right);
            var first = span - degree;
            if (first < row - halfBand || span > row + halfBand ||
                !ReadPointDropBasis(knots, parameter, span, basis))
                return null;
            for (var j = 0; j <= degree; j++)
                Entry(row, first + j) = basis[j];
        }

        // SolidCore nurbs/math.rs: RealMatrix::lu_decompose and for_back_points.
        for (var row = 0; row < count; row++)
        {
            var last = Math.Min(count - 1, row + halfBand);
            for (var column = row; column <= last; column++)
            {
                var sum = 0d;
                for (var k = Math.Max(0, column - halfBand); k < row; k++)
                    sum += Entry(row, k) * Entry(k, column);
                Entry(row, column) -= sum;
            }
            for (var lowerRow = row + 1; lowerRow <= last; lowerRow++)
            {
                var sum = 0d;
                for (var k = Math.Max(0, lowerRow - halfBand); k < row; k++)
                    sum += Entry(lowerRow, k) * Entry(k, row);
                var pivot = Entry(row, row);
                if (Math.Abs(pivot) < 1e-9)
                    return null;
                Entry(lowerRow, row) = (Entry(lowerRow, row) - sum) / pivot;
            }
        }

        var forward = new Vector2d[count];
        for (var row = 0; row < count; row++)
        {
            var sum = new Vector2d();
            for (var j = Math.Max(0, row - halfBand); j < row; j++)
                sum = new(sum.X + Entry(row, j) * forward[j].X, sum.Y + Entry(row, j) * forward[j].Y);
            forward[row] = new(points[row].X - sum.X, points[row].Y - sum.Y);
        }

        var controls = new Point2d[count];
        for (var row = count - 1; row >= 0; row--)
        {
            var diagonal = Entry(row, row);
            var magnitude = Math.Abs(diagonal);
            const double minimumNormal = 2.2250738585072014e-308;
            if (!((magnitude <= 1 && 1 < double.MaxValue * magnitude) ||
                (magnitude >= 1 && 1 > minimumNormal * magnitude)))
                return null;
            var factor = 1 / diagonal;
            var sum = new Vector2d();
            for (var j = row + 1; j <= Math.Min(count - 1, row + halfBand); j++)
                sum = new(sum.X + Entry(row, j) * controls[j].X, sum.Y + Entry(row, j) * controls[j].Y);
            controls[row] = new(factor * forward[row].X + (-factor) * sum.X,
                factor * forward[row].Y + (-factor) * sum.Y);
        }

        return new(degree, controls, knots);
    }

    // SolidCore nurbs/knots.rs: KnotVector::basis_eval_into, with interior parameters.
    private static bool ReadPointDropBasis(ReadOnlySpan<double> knots, double parameter, int span, Span<double> basis)
    {
        basis[0] = 1;
        for (var order = 1; order < basis.Length; order++)
        {
            var saved = 0d;
            for (var i = 0; i < order; i++)
            {
                var right = knots[span + i + 1] - parameter;
                var left = parameter - knots[span + i + 1 - order];
                var delta = right + left;
                if (delta < 1e-24)
                    return false;
                var coefficient = basis[i];
                basis[i] = saved + coefficient * (right / delta);
                saved = coefficient * (left / delta);
            }
            basis[order] = saved;
        }
        return true;
    }
}
