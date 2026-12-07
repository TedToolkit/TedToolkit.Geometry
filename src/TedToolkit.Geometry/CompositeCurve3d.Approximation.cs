// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmCompositeCurve::ApproximateCurve and sm_convert_to_BSplineCurves in USD BRep v1.0.2.

using System.Diagnostics.CodeAnalysis;
using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

/// <summary>A composite spline fit and its segment and joint diagnostics.</summary>
/// <param name="Curve">The assembled spline in composite parameters.</param>
/// <param name="MaximumSegmentDeviation">The largest sampled deviation reported by a child fit.</param>
/// <param name="MaximumJointGap">The largest measured endpoint gap before snapping an included joint.</param>
/// <param name="MaximumStoredGap">The largest supplied gap of an included joint, or null if absent.</param>
public sealed record CompositeCurveApproximationResult(BSplineCurve Curve, double MaximumSegmentDeviation,
    double MaximumJointGap, double? MaximumStoredGap);

public sealed partial class CompositeCurve3d
{
    /// <summary>Fits or retains each included segment and joins them in traversal order.</summary>
    /// <param name="tolerance">The finite positive model-space tolerance at each child fit's validation sites.</param>
    /// <param name="result">The assembled spline and diagnostics on success, otherwise null.</param>
    /// <param name="interval">A subinterval of the composite with positive width. Null uses its entire domain.</param>
    /// <param name="options">Child fitting options. Null reuses exact convertible splines and fits the other children.</param>
    /// <returns>False for an empty composite, an unrepresentable child fit, or a gap rejected by the spline join.</returns>
    /// <remarks>
    /// The spline join controls endpoint snapping. A sampled child error or measured gap can exceed the requested tolerance.
    /// The diagnostics describe the fitted children and the included internal joints. The closing seam is outside this join.
    /// The segment budget applies separately to each fitted leaf.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance, interval, or options are invalid.</exception>
    public bool TryApproximateAsJoinedSpline(double tolerance, [NotNullWhen(true)] out CompositeCurveApproximationResult? result,
        ParameterInterval? interval = null, CurveApproximationOptions? options = null)
    {
        result = null;
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        options ??= new(SplineRetention: SplineApproximationRetention.ReuseSource);
        CurveApproximation.ValidateOptions(options);
        if (_segments.Length == 0)
            return false;
        var domain = ValidateSubinterval(interval);
        if (domain.Length == 0)
            throw new ArgumentOutOfRangeException(nameof(interval), "The approximation interval must have positive width.");

        try
        {
            var segments = new List<BSplineJoinSegment>();
            var maximumDeviation = 0d;
            var maximumGap = 0d;
            double? maximumStored = null;
            var previous = default(Point3d);
            for (var i = 0; i < _segments.Length; i++)
            {
                if (!TryGetSlice(i, domain, out var target, out var source))
                    continue;
                if (source.Length == 0)
                    return false;
                var segment = _segments[i];
                BSplineCurve? fitted;
                if (segment.Curve is CompositeCurve3d composite)
                {
                    if (!composite.TryApproximateAsJoinedSpline(tolerance, out var nested, source, options))
                        return false;
                    fitted = nested.Curve;
                    maximumDeviation = Math.Max(maximumDeviation, nested.MaximumSegmentDeviation);
                    maximumGap = Math.Max(maximumGap, nested.MaximumJointGap);
                    IncludeStored(nested.MaximumStoredGap);
                }
                else
                {
                    fitted = FitLeaf(segment.Curve, source, tolerance, options, out var deviation);
                    if (fitted is null)
                        return false;
                    maximumDeviation = Math.Max(maximumDeviation, deviation);
                }

                var first = fitted.Evaluate(segment.Reversed ? fitted.DomainEnd : fitted.DomainStart);
                if (segments.Count != 0)
                {
                    var gap = first.OffsetFrom(previous).Length;
                    if (!double.IsFinite(gap))
                        return false;
                    maximumGap = Math.Max(maximumGap, gap);
                    IncludeStored(_segments[i - 1].GapToNext);
                }
                previous = fitted.Evaluate(segment.Reversed ? fitted.DomainStart : fitted.DomainEnd);
                segments.Add(new(fitted.Reparameterize(target), segment.Reversed));
            }

            var joined = BSplineCurve.Join(CollectionsMarshal.AsSpan(segments));
            if (joined is null)
                return false;
            result = new(joined, maximumDeviation, maximumGap, maximumStored);
            return true;

            void IncludeStored(double? gap)
            {
                if (gap is { } supplied)
                    maximumStored = Math.Max(maximumStored ?? 0, supplied);
            }
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static BSplineCurve? FitLeaf(ICurve3d curve, ParameterInterval source, double tolerance,
        CurveApproximationOptions options, out double deviation)
    {
        deviation = 0;
        if (options.SplineRetention == SplineApproximationRetention.ReuseSource && ConvertExact(curve) is { } exact)
            return exact.DomainStart == source.Min && exact.DomainEnd == source.Max ? exact : exact.Extract(source);

        var fitted = curve.ApproximateAsSpline(tolerance, [source.Min, source.Max], options);
        if (ConvertExact(fitted.Curve) is { } spline)
        {
            deviation = fitted.MaximumSampledDeviation;
            return spline;
        }

        // A finite projective spline can require signed or zero weights. Fit its Cartesian trace if it cannot be joined directly.
        if (!fitted.RetainedSource)
            return null;
        var polynomial = curve.ApproximateAsSpline(tolerance, [source.Min, source.Max],
            options with { SplineRetention = SplineApproximationRetention.AlwaysFit });
        deviation = polynomial.MaximumSampledDeviation;
        return ConvertExact(polynomial.Curve);
    }
}
