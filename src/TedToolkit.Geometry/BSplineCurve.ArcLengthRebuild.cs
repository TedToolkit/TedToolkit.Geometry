// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmBSplineCurve::RebuildCurveWithArcLengthParam in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>The cubic interpolant and measurements from an arc-length rebuild.</summary>
/// <param name="Curve">The rebuilt clamped polynomial cubic on [0, 1].</param>
/// <param name="RelativeChordError">The measured relative spacing error of the input samples.</param>
/// <param name="MaximumMidpointDeviation">The maximum one-way distance from a source sample-interval midpoint to the rebuild, or null if skipped.</param>
public readonly record struct CurveArcLengthRebuildResult(BSplineCurve Curve, double RelativeChordError, double? MaximumMidpointDeviation);

public sealed partial class BSplineCurve
{
    /// <summary>Rebuilds the curve as a cubic interpolant of chord-spaced samples after arc-length reparameterization.</summary>
    /// <param name="segmentCount">The number of sampling intervals, at least two. Zero uses the source control point count.</param>
    /// <param name="relativeChordTolerance">The finite, nonnegative relative spacing tolerance for sampling.</param>
    /// <param name="relativeLengthTolerance">The finite positive relative tolerance, at most one, for measuring section lengths.</param>
    /// <param name="measureDeviation">Whether to measure distances from the source at the sample-interval midpoints.</param>
    /// <returns>A cubic interpolant, the actual chord spacing error, and the optional measured distance.</returns>
    /// <remarks>
    /// The endpoint first-derivative vectors on the reparameterized source constrain the cubic directly.
    /// The deviation is sampled in one direction at finitely many parameters. Both one-sided seam derivatives
    /// remain independent when the original endpoints coincide.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The segment count or a tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The geometry, sample layout, or interpolant cannot be represented.</exception>
    public CurveArcLengthRebuildResult RebuildByArcLength(int segmentCount = 0, double relativeChordTolerance = 1e-3,
        double relativeLengthTolerance = 1e-8, bool measureDeviation = true)
    {
        var count = ResolveRebuildSegmentCount(segmentCount, _controlPoints.Length, relativeChordTolerance);
        var source = ReparameterizeByArcLength(relativeLengthTolerance);
        var sampling = source.SampleByChordLength(count, relativeChordTolerance);
        return CompleteArcLengthRebuild(sampling, source.EvaluateWithDerivative(source.DomainStart).Derivative,
            source.EvaluateWithDerivative(source.DomainEnd, SplineKnotSide.Left).Derivative, source.Evaluate, measureDeviation);
    }

    internal static int ResolveRebuildSegmentCount(int segmentCount, int controlCount, double relativeChordTolerance)
    {
        if (segmentCount != 0 && segmentCount < 2)
            throw new ArgumentOutOfRangeException(nameof(segmentCount));
        if (!(relativeChordTolerance >= 0 && double.IsFinite(relativeChordTolerance)))
            throw new ArgumentOutOfRangeException(nameof(relativeChordTolerance));

        var count = segmentCount == 0 ? controlCount : segmentCount;
        // The banded cubic system stores five coefficients per row. The rows include both
        // endpoints and one derivative constraint at each end.
        if (count > Array.MaxLength / 5 - 3)
            throw new ArgumentOutOfRangeException(nameof(segmentCount), "The cubic interpolation system would exceed the maximum array length.");
        return count;
    }

    internal static CurveArcLengthRebuildResult CompleteArcLengthRebuild((CurveSample3d[] Samples, double RelativeChordError) sampling,
        Vector3d startDerivative, Vector3d endDerivative, Func<double, SplineKnotSide, Point3d> evaluate, bool measureDeviation)
    {
        var (samples, chordError) = sampling;
        var points = new Point3d[samples.Length];
        for (var i = 0; i < points.Length; i++)
            points[i] = samples[i].Point;

        double[] parameters;
        try
        {
            parameters = GetInterpolationParameters(points, SplineInterpolationParameterization.ChordLength, minimumChordLength: 0);
        }
        catch (ArgumentException exception)
        {
            throw new ArithmeticException("The sampled positions cannot define distinct chord-length interpolation sites.", exception);
        }
        var curve = InterpolateCore(points, parameters, 3, [startDerivative], [endDerivative]);
        double? deviation = measureDeviation ? MeasureRebuildDeviation(curve, samples, evaluate) : null;
        return new(curve, chordError, deviation);
    }

    private static double MeasureRebuildDeviation(BSplineCurve curve, ReadOnlySpan<CurveSample3d> samples,
        Func<double, SplineKnotSide, Point3d> evaluate)
    {
        var maximum = 0d;
        for (var i = 1; i < samples.Length; i++)
        {
            var lower = samples[i - 1].Parameter;
            var upper = samples[i].Parameter;
            var midpoint = lower + (upper - lower) / 2;
            var side = midpoint == upper ? SplineKnotSide.Left : SplineKnotSide.Right;
            // Sample in the same parameterization that produced the bounds of this interval.
            var point = evaluate(midpoint, side);
            var solution = curve.DropPoint(point).Solution ??
                throw new ArithmeticException("A finite midpoint projection onto the rebuilt spline could not be computed.");
            maximum = Math.Max(maximum, solution.Distance);
        }
        return maximum;
    }
}
