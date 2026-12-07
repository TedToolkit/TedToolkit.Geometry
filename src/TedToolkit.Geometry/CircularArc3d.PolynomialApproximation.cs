// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's nurbs/crv_approx.rs. See NOTICE.

namespace TedToolkit.Geometry;

public readonly partial record struct CircularArc3d
{
    /// <summary>Estimates the number of controls for a polynomial fit to this arc.</summary>
    /// <param name="relativeTolerance">A finite positive radial tolerance as a fraction of the radius.
    /// Clamped to [1e-6, 1], or [1e-5, 1] for degree two.</param>
    /// <param name="degree">The fit degree, from two through four.</param>
    /// <param name="controlIndexFunction">An optional function from sweep degrees and clamped tolerance to the
    /// zero-based last control index. When omitted, uses the standard table for the degree.</param>
    /// <returns>The ceiling of the table value plus one.</returns>
    /// <exception cref="ArgumentException">The tolerance, degree, sweep, or custom function result is invalid.</exception>
    public int EstimatePolynomialControlPointCount(double relativeTolerance, int degree = 3,
        BSplineSurfaceFunction? controlIndexFunction = null)
    {
        if (!(relativeTolerance > 0 && double.IsFinite(relativeTolerance)))
            throw new ArgumentOutOfRangeException(nameof(relativeTolerance));
        if (degree is < 2 or > 4)
            throw new ArgumentOutOfRangeException(nameof(degree));
        var sweep = EndAngleRadians - StartAngleRadians;
        if (!(sweep > 0))
            throw new ArgumentOutOfRangeException(nameof(EndAngleRadians), "The arc must have a positive sweep.");
        var tolerance = Math.Clamp(relativeTolerance, degree == 2 ? 1e-5 : 1e-6, 1);
        var degrees = Math.Min(360, sweep * (180 / Math.PI));
        var index = Math.Ceiling((controlIndexFunction ?? GetPolynomialControlIndexFunction(degree))
            .Evaluate(degrees, tolerance, SplineKnotSide.Left, SplineKnotSide.Left));
        if (!(index >= degree && index < int.MaxValue))
            throw new ArgumentException("The table must yield a representable control count for the degree.", nameof(controlIndexFunction));
        return (int)index + 1;
    }

    /// <summary>Gets the shared table interpolant for estimating the polynomial fit size.</summary>
    /// <param name="degree">The fit degree, from two through four.</param>
    /// <returns>A bilinear function of sweep in degrees and relative radial tolerance.
    /// Its value estimates the zero-based last control index.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The degree is outside the supported range.</exception>
    public static BSplineSurfaceFunction GetPolynomialControlIndexFunction(int degree) =>
        degree is >= 2 and <= 4 ? PolynomialControlTables.Functions[degree - 2] : throw new ArgumentOutOfRangeException(nameof(degree));

    /// <summary>Fits a nonrational spline to the arc with the requested degree and control count.</summary>
    /// <param name="controlPointCount">The number of controls, at least the degree plus one.</param>
    /// <param name="degree">The fit degree, from two through four.</param>
    /// <param name="startPoint">Optional exact first point, for joining a neighboring curve.</param>
    /// <param name="endPoint">Optional exact last point, for joining a neighboring curve.</param>
    /// <returns>A polynomial spline on [0, 1] with endpoint tangents derived from the arc.</returns>
    /// <remarks>The quadratic fit with three controls uses the midpoint between the closest points
    /// on the tangent lines. Higher-count fits use least squares. Samples use affine angular spacing.</remarks>
    /// <exception cref="ArgumentException">The arc, degree, point count, or endpoints are invalid.</exception>
    /// <exception cref="ArithmeticException">The tangent intersection or spline fit cannot be computed.</exception>
    public BSplineCurve ApproximateAsPolynomial(int controlPointCount, int degree = 3, Point3d? startPoint = null,
        Point3d? endPoint = null) => BSplineCurve.ApproximateCircularArc(this, controlPointCount, degree, startPoint, endPoint);

    private static class PolynomialControlTables
    {
        internal static readonly BSplineSurfaceFunction[] Functions =
        [
            Create([
                8, 7, 6, 5, 4, 3, 2,
                38, 30, 20, 13, 8, 5, 4,
                68, 56, 34, 21, 13, 8, 5,
                98, 81, 48, 29, 17, 10, 7,
                128, 109, 62, 37, 22, 13, 9,
                158, 135, 76, 45, 26, 15, 10,
                188, 161, 90, 53, 31, 18, 12,
                218, 185, 105, 61, 35, 20, 13,
                248, 211, 120, 69, 39, 23, 15,
            ]),
            Create([
                4, 3, 3, 3, 3, 3, 3,
                21, 12, 8, 5, 4, 3, 3,
                39, 22, 13, 8, 6, 4, 4,
                56, 31, 18, 11, 7, 5, 4,
                74, 40, 23, 14, 9, 6, 5,
                92, 49, 29, 17, 11, 7, 5,
                108, 59, 34, 20, 12, 8, 6,
                124, 67, 38, 23, 14, 9, 6,
                140, 74, 43, 26, 16, 10, 7,
            ]),
            Create([
                4, 4, 4, 4, 4, 4, 4,
                8, 6, 5, 4, 4, 4, 4,
                12, 9, 7, 6, 5, 4, 4,
                16, 12, 9, 8, 6, 5, 4,
                20, 15, 11, 9, 7, 6, 5,
                24, 18, 13, 10, 8, 7, 5,
                28, 20, 15, 11, 9, 7, 6,
                32, 23, 17, 13, 10, 8, 6,
                36, 26, 19, 14, 11, 9, 7,
            ]),
        ];

        private static BSplineSurfaceFunction Create(ReadOnlySpan<double> values) =>
            BSplineSurfaceFunction.InterpolateGrid(values, [0, 45, 90, 135, 180, 225, 270, 315, 360],
                [1e-6, 1e-5, 1e-4, 1e-3, 1e-2, .1, 1], 1, 1);
    }
}
