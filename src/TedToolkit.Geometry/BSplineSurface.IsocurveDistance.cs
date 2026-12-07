// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts SmSurface::CalculateApproxIsoCurveDistance in USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Estimates the separation of the constant-U sections at the two supplied U bounds.</summary>
    /// <param name="interval">The inclusive U range between the sections, within the active domain.</param>
    /// <param name="alongInterval">The V sampling range, or null for the active V domain.</param>
    /// <param name="samplesAlong">The number of equally spaced V samples, including both ends. At least two.</param>
    /// <param name="samplesBetween">The number of equally spaced U samples, including both bounds. At least two.</param>
    /// <returns>The maximum root sum of squares of the sampled chords from the lower U section, in model units.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A range is outside its active domain or a sample count is too small.</exception>
    /// <exception cref="ArithmeticException">The estimate exceeds the finite coordinate range.</exception>
    public double EstimateIsoCurveDistanceU(ParameterInterval interval, ParameterInterval? alongInterval = null,
        int samplesAlong = 5, int samplesBetween = 4) =>
        EstimateIsoCurveDistance(true, interval, alongInterval, samplesAlong, samplesBetween);

    /// <summary>Estimates the separation of the constant-V sections at the two supplied V bounds.</summary>
    /// <param name="interval">The inclusive V range between the sections, within the active domain.</param>
    /// <param name="alongInterval">The U sampling range, or null for the active U domain.</param>
    /// <param name="samplesAlong">The number of equally spaced U samples, including both ends. At least two.</param>
    /// <param name="samplesBetween">The number of equally spaced V samples, including both bounds. At least two.</param>
    /// <returns>The maximum root sum of squares of the sampled chords from the lower V section, in model units.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A range is outside its active domain or a sample count is too small.</exception>
    /// <exception cref="ArithmeticException">The estimate exceeds the finite coordinate range.</exception>
    public double EstimateIsoCurveDistanceV(ParameterInterval interval, ParameterInterval? alongInterval = null,
        int samplesAlong = 5, int samplesBetween = 4) =>
        EstimateIsoCurveDistance(false, interval, alongInterval, samplesAlong, samplesBetween);

    private double EstimateIsoCurveDistance(bool alongU, ParameterInterval interval, ParameterInterval? alongInterval,
        int samplesAlong, int samplesBetween)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(samplesAlong, 2);
        ArgumentOutOfRangeException.ThrowIfLessThan(samplesBetween, 2);
        var across = alongU ? DomainU : DomainV;
        var along = alongU ? DomainV : DomainU;
        var sampleRange = alongInterval ?? new ParameterInterval(along.Start, along.End);
        if (!(across.Start <= interval.Min && interval.Min <= interval.Max && interval.Max <= across.End))
            throw new ArgumentOutOfRangeException(nameof(interval));
        if (!(along.Start <= sampleRange.Min && sampleRange.Min <= sampleRange.Max && sampleRange.Max <= along.End))
            throw new ArgumentOutOfRangeException(nameof(alongInterval));
        return SampleIsoCurveDistance(alongU, interval, sampleRange, samplesAlong, samplesBetween);
    }

    private double SampleIsoCurveDistance(bool alongU, ParameterInterval interval, ParameterInterval sampleRange,
        int samplesAlong, int samplesBetween)
    {
        if (interval.Min == interval.Max)
            return 0;
        var maximum = 0d;
        for (var i = 0; i < samplesAlong; i++)
        {
            var fixedParameter = sampleRange.Evaluate((double)i / (samplesAlong - 1));
            var anchor = alongU ? Evaluate(interval.Min, fixedParameter) : Evaluate(fixedParameter, interval.Min);
            var norm = 0d;
            for (var j = 1; j < samplesBetween; j++)
            {
                var parameter = interval.Evaluate((double)j / (samplesBetween - 1));
                var point = alongU ? Evaluate(parameter, fixedParameter) : Evaluate(fixedParameter, parameter);
                // Each chord starts at the lower section, including for interior samples.
                norm = double.Hypot(norm, point.OffsetFrom(anchor).Length);
            }
            maximum = Math.Max(maximum, norm);
        }
        if (!double.IsFinite(maximum))
            throw new ArithmeticException("The sampled isocurve separation exceeds the finite coordinate range.");
        return maximum;
    }
}
