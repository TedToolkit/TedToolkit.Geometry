// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry;

public sealed partial class HomogeneousBSplineCurve
{
    /// <inheritdoc cref="BSplineCurve.GetTrimInterval"/>
    public ParameterInterval GetTrimInterval(ParameterInterval interval, double zoneTolerance = SplineTrim.DefaultZoneTolerance) =>
        SplineTrim.Resolve(this, _knots, Degree, interval, zoneTolerance, rationalModel: true).Interval;

    /// <inheritdoc cref="BSplineCurve.Trim(ParameterInterval, double)"/>
    public HomogeneousBSplineCurve Trim(ParameterInterval interval, double zoneTolerance = SplineTrim.DefaultZoneTolerance) =>
        Trim(interval, zoneTolerance, rational: true, planar: false, preserveShortSpans: false);

    /// <inheritdoc cref="BSplineCurve.GetDegenerateSpans"/>
    public ParameterInterval[] GetDegenerateSpans(double tolerance) => SplineDegenerateSpans.Find(this, tolerance);

    /// <inheritdoc cref="BSplineCurve.RemoveDegenerateSpans"/>
    public (HomogeneousBSplineCurve Curve, int RemovedCount) RemoveDegenerateSpans(double tolerance) =>
        SplineDegenerateSpans.Remove(this, tolerance);

    internal HomogeneousBSplineCurve Trim(ParameterInterval interval, double zoneTolerance,
        bool rational, bool planar, bool preserveShortSpans)
    {
        var trim = SplineTrim.Resolve(this, _knots, Degree, interval, zoneTolerance, rationalModel: rational && !planar);
        if (trim.Interval.Min == DomainStart && trim.Interval.Max == DomainEnd)
            return this;
        var result = Extract(trim.Interval);
        if (!SplineTrim.NeedsCleanup(result, result.Knots, Degree, trim, rational, preserveShortSpans))
            return result;
        // An algebraic cut can retain a projective pole. A geometric removal requires Cartesian length.
        if (Array.Exists(result._controls, point => point.Weight == 0 || Math.Sign(point.Weight) != Math.Sign(result._controls[0].Weight)))
            return result;
        return result.RemoveDegenerateSpans(zoneTolerance).Curve;
    }
}
