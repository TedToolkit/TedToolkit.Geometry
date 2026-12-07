// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the sampling and certified comparison in SolidCore's solidcore-ops/src/curve_fit.rs::rebuild.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    private const int MaximumRebuildControlPoints = 4096;

    /// <summary>Rebuilds this clamped polynomial curve in a uniform spline space on [0, 1].</summary>
    /// <param name="degree">The target degree, from one through 17.</param>
    /// <param name="spans">The number of positive-width knot spans. Degree plus spans must be between 3 and 4096.</param>
    /// <returns>The fitted curve and a whole-domain deviation bound at corresponding normalized parameters.</returns>
    /// <remarks>The least-squares fit holds both endpoints and uses four samples per control point plus one.</remarks>
    /// <exception cref="ArgumentException">The curve, degree, or span count is unsupported.</exception>
    /// <exception cref="ArithmeticException">The approximation or certificate could not be computed in double precision.</exception>
    public (BSplineCurve Curve, double DeviationBound) RebuildUniform(int degree, int spans)
    {
        RequirePolynomialDeviationCurve();
        ArgumentOutOfRangeException.ThrowIfLessThan(degree, 1);
        ArgumentOutOfRangeException.ThrowIfGreaterThan(degree, MaximumDeviationDegree);
        ArgumentOutOfRangeException.ThrowIfLessThan(spans, 1);
        var count = (long)degree + spans;
        if (count is < 3 or > MaximumRebuildControlPoints)
            throw new ArgumentOutOfRangeException(nameof(spans), "Degree plus spans must be between 3 and 4096.");

        var unit = Reparameterize(new(0, 1));
        var knots = SplineKnots.CreateUniformClamped((int)count, degree);

        var parameters = new double[4 * (int)count + 1];
        var points = new Point3d[parameters.Length];
        for (var k = 0; k < parameters.Length; k++)
        {
            var t = k / (parameters.Length - 1d);
            parameters[k] = t;
            points[k] = unit.Evaluate(t);
        }

        var fitted = FitRebuildSamples(points, parameters, degree, knots);
        return (fitted, unit.GetCertifiedDeviationBound(fitted));
    }

    internal static BSplineCurve FitRebuildSamples(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> parameters,
        int degree, ReadOnlySpan<double> knots)
    {
        if (points[1..].IndexOfAnyExcept(points[0]) < 0)
        {
            var controls = new Point3d[knots.Length - degree - 1];
            controls.AsSpan().Fill(points[0]);
            return new(degree, controls, knots);
        }
        return SolveApproximation(points, parameters, degree, knots, [], []) ??
            throw new ArithmeticException("The least-squares curve could not be rebuilt.");
    }
}
