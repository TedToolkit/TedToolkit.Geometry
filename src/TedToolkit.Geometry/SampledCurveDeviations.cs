// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the station drops in SolidCore's query/deviation.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A sampled point on a source curve and its closest point on the target geometry.</summary>
/// <param name="SourceParameter">The parameter in the original source curve.</param>
/// <param name="SourcePoint">The sampled position.</param>
/// <param name="TargetPoint">The closest point found on the target.</param>
/// <param name="Distance">The model-space distance between the points.</param>
public readonly record struct CurveDeviationSample(double SourceParameter, Point3d SourcePoint, Point3d TargetPoint, double Distance);

/// <summary>The measured deviation and its ordered sample pairs.</summary>
/// <param name="WorstSample">The first sample attaining the largest measured distance.</param>
/// <param name="Samples">The successful drops in increasing source-parameter order.</param>
/// <param name="CertifiedUpperBound">An upper bound for the entire curve where the corresponding-spline certificate applies.</param>
public sealed record SampledCurveDeviation(CurveDeviationSample WorstSample, ImmutableArray<CurveDeviationSample> Samples,
    double? CertifiedUpperBound);

/// <summary>The largest sampled error from a specified offset distance.</summary>
/// <param name="Error">The absolute difference between the measured and requested distance at the worst sample.</param>
/// <param name="WorstSample">The first sample attaining that error.</param>
public readonly record struct SampledOffsetError(double Error, CurveDeviationSample WorstSample);

/// <summary>Measures sampled deviation by dropping evenly spaced curve stations onto target geometry.</summary>
public static class SampledCurveDeviations
{
    /// <summary>Measures directed deviation from a source curve to a bounded target curve.</summary>
    /// <param name="source">A curve with a finite natural parameter interval.</param>
    /// <param name="target">A bounded curve supported by <see cref="CurvePointDrops.DropPoint"/>.</param>
    /// <param name="sampleCount">The number of evenly spaced stations including both endpoints, from 2 through 10,000.</param>
    /// <returns>The measured deviation, or null if no station could be dropped.</returns>
    /// <remarks>The largest sample measures only the stations. Clamped polynomial splines sharing their natural domain can also supply a whole-curve bound.</remarks>
    /// <exception cref="ArgumentNullException">Either curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A natural interval is nonfinite or the sample count is out of range.</exception>
    /// <exception cref="NotSupportedException">The target curve does not support point drops.</exception>
    /// <exception cref="ArithmeticException">A point or distance exceeds the available precision.</exception>
    public static SampledCurveDeviation? MeasureToCurve(ICurve3d source, ICurve3d target, int sampleCount)
    {
        ArgumentNullException.ThrowIfNull(target);
        var domain = ReadNaturalInterval(source, sampleCount);
        var samples = ReadSamples(source, domain, sampleCount, point => target.DropPoint(point).Solution?.Point);
        return Summarize(samples, TryReadBound(source, target));
    }

    /// <summary>Measures directed deviation from a curve to a bounded surface rectangle.</summary>
    /// <param name="source">A curve with a finite natural parameter interval.</param>
    /// <param name="target">A plane, spline, extrusion or supported analytic surface.</param>
    /// <param name="domain">The closed rectangle in the target surface's own parameters.</param>
    /// <param name="sampleCount">The number of evenly spaced stations including both endpoints, from 2 through 10,000.</param>
    /// <returns>The measured deviation, or null if no station could be dropped.</returns>
    /// <exception cref="ArgumentNullException">Either the source or the target is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The source interval, surface rectangle or station count is invalid.</exception>
    /// <exception cref="NotSupportedException">The target cannot supply a supported bounded projection.</exception>
    /// <exception cref="ArithmeticException">A point or distance exceeds the available precision.</exception>
    public static SampledCurveDeviation? MeasureToSurface(ICurve3d source, ISurface3d target, Bounds2d domain, int sampleCount)
    {
        ArgumentNullException.ThrowIfNull(target);
        var interval = ReadNaturalInterval(source, sampleCount);
        if (!domain.IsValid || !domain.IsBounded || !double.IsFinite(domain.Width) || !double.IsFinite(domain.Height))
            throw new ArgumentOutOfRangeException(nameof(domain));

        if (target is PlanarSurface3d plane)
            return Summarize(ReadSamples(source, interval, sampleCount,
                point => plane.TryDropPoint(point, out var drop, domain) ? drop.Point : null), null);
        if (target is LinearExtrusionSurface3d extrusion)
        {
            var form = extrusion.ToMappedSplineForm(domain);
            return Summarize(ReadSamples(source, interval, sampleCount,
                point => form.TryDropPoint(point, out var drop) ? drop.Point : null), null);
        }

        var (spline, bounds) = ReadSurfaceSpline(target, domain);
        return Summarize(ReadSamples(source, interval, sampleCount,
            point => spline.TryDropPoint(point, out var drop, bounds) ? drop.Point : null), null);
    }

    /// <summary>Measures the worst sampled error from a specified distance to a target curve.</summary>
    /// <param name="source">A curve with a finite natural parameter interval.</param>
    /// <param name="target">A bounded curve supported by <see cref="CurvePointDrops.DropPoint"/>.</param>
    /// <param name="expectedDistance">The finite nonnegative reference distance.</param>
    /// <param name="sampleCount">The number of evenly spaced stations including both endpoints, from 2 through 10,000.</param>
    /// <returns>The worst sampled error, or null if no station could be dropped.</returns>
    /// <exception cref="ArgumentNullException">Either curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A natural interval, expected distance or station count is invalid.</exception>
    /// <exception cref="NotSupportedException">The target curve does not support point drops.</exception>
    /// <exception cref="ArithmeticException">A point or distance exceeds the available precision.</exception>
    public static SampledOffsetError? MeasureOffsetError(ICurve3d source, ICurve3d target, double expectedDistance, int sampleCount)
    {
        ArgumentNullException.ThrowIfNull(target);
        if (!(expectedDistance >= 0 && double.IsFinite(expectedDistance)))
            throw new ArgumentOutOfRangeException(nameof(expectedDistance));
        var domain = ReadNaturalInterval(source, sampleCount);
        SampledOffsetError? worst = null;
        foreach (var sample in ReadSamples(source, domain, sampleCount, point => target.DropPoint(point).Solution?.Point))
        {
            var error = Math.Abs(sample.Distance - expectedDistance);
            if (worst is null || error > worst.Value.Error)
                worst = new(error, sample);
        }
        return worst;
    }

    private static ParameterInterval ReadNaturalInterval(ICurve3d source, int sampleCount)
    {
        ArgumentNullException.ThrowIfNull(source);
        if (sampleCount is < 2 or > 10_000)
            throw new ArgumentOutOfRangeException(nameof(sampleCount));
        var interval = ParameterInterval.FromEndpoints(source.DomainStart, source.DomainEnd);
        if (!(interval.Length >= 0 && double.IsFinite(interval.Length)))
            throw new ArgumentOutOfRangeException(nameof(source), "Sampling requires a finite natural parameter interval.");
        return interval;
    }

    private static IEnumerable<CurveDeviationSample> ReadSamples(ICurve3d source, ParameterInterval interval, int count,
        Func<Point3d, Point3d?> drop)
    {
        for (var i = 0; i < count; i++)
        {
            var t = interval.Evaluate(i / (count - 1d));
            var point = source.Evaluate(t, i == count - 1 ? SplineKnotSide.Left : SplineKnotSide.Right);
            if (!point.IsFinite)
                throw new ArithmeticException("A deviation station exceeds the finite range.");
            if (drop(point) is not { } foot)
                continue;
            var distance = foot.OffsetFrom(point).Length;
            if (!double.IsFinite(distance))
                throw new ArithmeticException("The deviation distance exceeds the finite range.");
            yield return new(t, point, foot, distance);
        }
    }

    private static SampledCurveDeviation? Summarize(IEnumerable<CurveDeviationSample> samples, double? bound)
    {
        var pairs = ImmutableArray.CreateBuilder<CurveDeviationSample>();
        var worst = default(CurveDeviationSample);
        foreach (var sample in samples)
        {
            if (pairs.Count == 0 || sample.Distance > worst.Distance)
                worst = sample;
            pairs.Add(sample);
        }
        return pairs.Count == 0 ? null : new(worst, pairs.ToImmutable(), bound is { } maximum ? Math.Max(maximum, worst.Distance) : null);
    }

    private static double? TryReadBound(ICurve3d source, ICurve3d target)
    {
        if (source is not BSplineCurve a || target is not BSplineCurve b || a.DomainStart != b.DomainStart || a.DomainEnd != b.DomainEnd)
            return null;
        try
        {
            var first = ReadPolynomial(a);
            var second = ReadPolynomial(b);
            return first is not null && second is not null ? first.GetCertifiedDeviationBound(second) : null;
        }
        catch (Exception exception) when (exception is ArgumentException or ArithmeticException)
        {
            return null;
        }

        static BSplineCurve? ReadPolynomial(BSplineCurve curve)
        {
            var weights = curve.Weights;
            if (weights.IsEmpty)
                return curve;
            foreach (var weight in weights)
                if (weight != weights[0])
                    return null;
            return BSplineCurve.FromControlNet(curve.Degree, curve.ControlPoints, curve.Knots);
        }
    }

    private static (BSplineSurface Spline, Bounds2d Bounds) ReadSurfaceSpline(ISurface3d surface, Bounds2d domain)
    {
        if (surface is BSplineSurface spline)
            return (spline, spline.ValidateActiveDomain(domain, nameof(domain)));
        if (surface is PlacedRevolutionSurface3d revolution)
        {
            var form = SurfaceSplineForm.Create(new RevolutionFaceLabel(revolution), domain);
            return (form.Spline, form.ModeledDomain);
        }
        if (CertifiedSurfaceExtensions.GetAnalyticSplineLabel(surface) is { } label)
        {
            var form = SurfaceSplineForm.CreateOnOwnArcs(label, domain);
            return (form.Spline, form.ModeledDomain);
        }
        throw new NotSupportedException("A plane, spline, extrusion or supported analytic surface is required.");
    }
}
