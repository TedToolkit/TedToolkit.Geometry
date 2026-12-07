// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts approx_end_directions in solidcore/src/nurbs/crv_fit/end_directions.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    private readonly record struct DirectionalFit(BSplineCurve Curve, double? StartReach, double? EndReach);

    private static DirectionalFit FitDirectionSamples(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> parameters,
        int degree, ReadOnlySpan<double> knots, Vector3d? start, Vector3d? end, CancellationToken cancellationToken)
    {
        if (start is null && end is null)
            return new(FitRebuildSamples(points, parameters, degree, knots), null, null);

        var controlCount = knots.Length - degree - 1;
        var firstFree = start.HasValue ? 2 : 1;
        var endFree = end.HasValue ? controlCount - 2 : controlCount - 1;
        var freeCount = endFree - firstFree;
        var matrix = new RefitNormalEquations(freeCount, Math.Max(0, Math.Min(degree, freeCount - 1)));
        var x = matrix.RightHandSide;
        var y = new double[freeCount];
        var z = new double[freeCount];
        var startColumn = new double[freeCount];
        var endColumn = new double[freeCount];

        var origin = points[0];
        var scale = 0d;
        foreach (var point in points)
            scale = Math.Max(scale, point.OffsetFrom(origin).MaximumMagnitude);
        if (!double.IsFinite(scale))
            throw new ArithmeticException("The fitting coordinates exceed the finite range.");
        if (scale == 0)
            scale = 1;
        var last = points[^1].OffsetFrom(origin).Divide(scale);
        Span<double> basis = stackalloc double[degree + 1];
        double aa = 0, bb = 0, ab = 0;
        Vector3d ra = default, rb = default;
        for (var i = 1; i < points.Length - 1; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var first = SplineBasis.Evaluate(knots, parameters[i], basis, [], SplineKnotSide.Left);
            var alpha = start.HasValue ? ReadBasis(basis, first, 1) : 0;
            var beta = end.HasValue ? ReadBasis(basis, first, controlCount - 2) : 0;
            var residual = points[i].OffsetFrom(origin).Divide(scale)
                .Subtract(last.Scale(ReadBasis(basis, first, controlCount - 1) + beta));
            aa += alpha * alpha;
            bb += beta * beta;
            ab += alpha * beta;
            ra = ra.Add(residual.Scale(alpha));
            rb = rb.Add(residual.Scale(beta));
            var lower = Math.Max(first, firstFree);
            var upper = Math.Min(first + degree + 1, endFree);
            for (var j = lower; j < upper; j++)
            {
                var value = basis[j - first];
                var row = j - firstFree;
                x[row] += value * residual.X;
                y[row] += value * residual.Y;
                z[row] += value * residual.Z;
                startColumn[row] += value * alpha;
                endColumn[row] += value * beta;
                for (var k = lower; k <= j; k++)
                    matrix.Add(row, k - firstFree, value * basis[k - first]);
            }
        }

        var startSolution = (double[])startColumn.Clone();
        var endSolution = (double[])endColumn.Clone();
        if (freeCount > 0 && (!matrix.TrySolve(stabilize: false) || !matrix.SolveFactored(y) || !matrix.SolveFactored(z) ||
                !matrix.SolveFactored(startSolution) || !matrix.SolveFactored(endSolution)))
            throw new ArithmeticException("The directional fitting system is singular.");
        // Eliminate the free controls before solving for the one or two endpoint leg lengths.
        for (var row = 0; row < freeCount; row++)
        {
            var value = new Vector3d(x[row], y[row], z[row]);
            aa -= startColumn[row] * startSolution[row];
            bb -= endColumn[row] * endSolution[row];
            ab -= startColumn[row] * endSolution[row];
            ra = ra.Subtract(value.Scale(startColumn[row]));
            rb = rb.Subtract(value.Scale(endColumn[row]));
        }
        var outwardStart = start.GetValueOrDefault();
        var outwardEnd = end.GetValueOrDefault().Scale(-1);
        var b0 = ra.Dot(outwardStart);
        var b1 = rb.Dot(outwardEnd);
        var coupling = ab * outwardStart.Dot(outwardEnd);
        var startLength = 0d;
        var endLength = 0d;
        const double minimumPivot = 1e-9;
        if (start.HasValue)
        {
            if (!(aa >= minimumPivot))
                throw new ArithmeticException("The starting direction could not be resolved by the samples.");
            var ratio = coupling / aa;
            bb -= ratio * coupling;
            b1 -= ratio * b0;
        }
        if (end.HasValue)
        {
            if (!(bb >= minimumPivot))
                throw new ArithmeticException("The ending direction could not be resolved by the samples.");
            endLength = b1 / bb;
        }
        if (start.HasValue)
            startLength = (b0 - coupling * endLength) / aa;
        if (!double.IsFinite(startLength * scale) || !double.IsFinite(endLength * scale))
            throw new ArithmeticException("An endpoint leg length exceeds the finite range.");

        var controls = new Point3d[controlCount];
        controls[0] = origin;
        controls[^1] = points[^1];
        var firstLeg = outwardStart.Scale(startLength);
        var lastLeg = outwardEnd.Scale(endLength);
        if (start.HasValue)
            controls[1] = origin.Along(outwardStart, startLength * scale);
        if (end.HasValue)
            controls[^2] = points[^1].Along(outwardEnd, endLength * scale);
        for (var i = 0; i < freeCount; i++)
        {
            var offset = new Vector3d(x[i], y[i], z[i]).Subtract(firstLeg.Scale(startSolution[i])).Subtract(lastLeg.Scale(endSolution[i]));
            controls[firstFree + i] = origin.Along(offset, scale);
        }
        if (Array.Exists(controls, point => !point.IsFinite))
            throw new ArithmeticException("A fitted control point exceeds the finite range.");
        return new(new BSplineCurve(degree, controls, knots), start.HasValue ? startLength * scale : null,
            end.HasValue ? endLength * scale : null);

        static double ReadBasis(ReadOnlySpan<double> values, int first, int index) =>
            (uint)(index - first) < (uint)values.Length ? values[index - first] : 0;
    }
}
