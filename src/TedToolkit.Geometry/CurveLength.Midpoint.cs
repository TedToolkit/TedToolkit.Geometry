// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-kernel/src/query/api_queries.rs::curve_length_and_midpoint.

namespace TedToolkit.Geometry;

public static partial class CurveLength
{
    /// <summary>Measures a curve's arc length and the point halfway along that length.</summary>
    /// <param name="curve">The spatial curve in its original parameter chart.</param>
    /// <param name="interval">The bounded, increasing interval to measure.</param>
    /// <param name="cancellationToken">Cancels curve length certification and the station search.</param>
    /// <returns>The length and finite midpoint, or null when the length is zero or nonfinite or the midpoint is nonfinite.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The interval is invalid or outside the curve's domain.</exception>
    /// <exception cref="NotSupportedException">The curve has no available length or station calculation.</exception>
    /// <exception cref="ArithmeticException">The length or station cannot be resolved to the required precision.</exception>
    public static (double Length, Point3d Midpoint)? GetLengthAndMidpoint(this ICurve3d curve,
        ParameterInterval interval, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (!(curve.DomainStart <= interval.Min && interval.Min <= interval.Max && interval.Max <= curve.DomainEnd &&
              double.IsFinite(interval.Min) && double.IsFinite(interval.Max) && double.IsFinite(interval.Length)))
            throw new ArgumentOutOfRangeException(nameof(interval));
        cancellationToken.ThrowIfCancellationRequested();
        if (interval.Length == 0)
            return null;

        const double relativeAccuracy = 1e-9;
        // The native conic solver uses degrees, while the managed conics use angles in radians
        // or the fraction of an angular sweep. Other curves retain their original parameter clock.
        var nativeWidth = curve switch
        {
            Circle3d or CircularArc3d or Ellipse3d => interval.Length * (180 / Math.PI),
            EllipticalArc3d arc => interval.Length * Math.Abs(arc.SweepRadians) * (180 / Math.PI),
            _ => interval.Length,
        };
        var shortClock = nativeWidth <= Line3d.EffectiveZero;
        double length;
        var parameter = interval.Min + interval.Length * .5;
        switch (curve)
        {
            case LineSegment3d line:
                length = line.End.OffsetFrom(line.Start).Length * interval.Length;
                break;
            case Line3d line:
                length = line.Direction.Length * interval.Length;
                break;
            case Circle3d circle:
                length = circle.Radius * interval.Length;
                break;
            case CircularArc3d arc:
                length = arc.Circle.Radius * interval.Length;
                break;
            case Polyline3d polyline:
                // A degree-one spline keeps the native integer vertex clock.
                var chain = polyline.ToBSplineCurve();
                length = chain.GetArcLength(interval, relativeAccuracy);
                if (NeedsStation(length))
                    parameter = chain.FindParameterAtArcLength(interval.Min, length * .5, relativeAccuracy).Parameter;
                break;
            case BSplineCurve spline:
                length = spline.GetArcLength(interval, relativeAccuracy);
                if (NeedsStation(length))
                    parameter = spline.FindParameterAtArcLength(interval.Min, length * .5, relativeAccuracy).Parameter;
                break;
            case HomogeneousBSplineCurve spline:
                length = spline.GetArcLength(interval, relativeAccuracy);
                if (NeedsStation(length))
                    parameter = spline.FindParameterAtArcLength(interval.Min, length * .5, relativeAccuracy).Parameter;
                break;
            case Ellipse3d ellipse:
                return MeasureEllipse(new(ellipse, interval.Min, interval.Length));
            case EllipticalArc3d elliptical:
                return MeasureEllipse(new(elliptical.Ellipse,
                    elliptical.StartAngleRadians + elliptical.SweepRadians * interval.Min,
                    elliptical.SweepRadians * interval.Length));
            default:
                if (!TryReadStationLength(curve, interval.Min, interval.Max, double.MaxValue, cancellationToken, out var coarse))
                    throw new NotSupportedException("The curve representation cannot supply a finite length enclosure.");
                if (!Positive(coarse.Upper))
                    return null;
                var width = Math.Max(double.Epsilon, coarse.Upper * relativeAccuracy);
                if (!curve.TryGetLengthBounds(interval, width, out var bounds, cancellationToken))
                    throw new ArithmeticException("The arc length could not be resolved to the requested relative tolerance.");
                length = bounds.Lower + (bounds.Upper - bounds.Lower) * .5;
                if (!Positive(length))
                    return null;
                if (NeedsStation(length))
                {
                    if (!curve.TryEncloseParameterAtLength(interval, interval.Min, length * .5, width,
                            out var station, cancellationToken))
                        throw new ArithmeticException("The midpoint's arc-length station could not be resolved.");
                    parameter = station.Parameter;
                }
                break;
        }
        if (!Positive(length))
            return null;
        cancellationToken.ThrowIfCancellationRequested();
        var midpoint = curve.Evaluate(NeedsStation(length) ? interval.Clamp(parameter) : interval.Min);
        return midpoint.IsFinite ? (length, midpoint) : null;

        bool NeedsStation(double value) => Positive(value) && !shortClock && value * .5 > 0;

        (double Length, Point3d Midpoint)? MeasureEllipse(EllipticalArc3d arc)
        {
            if (arc.SweepRadians == 0)
                return null;
            var spline = arc.ToBSplineCurve();
            var range = new ParameterInterval(spline.DomainStart, spline.DomainEnd);
            var arcLength = spline.GetArcLength(range, relativeAccuracy);
            if (!Positive(arcLength))
                return null;
            var point = NeedsStation(arcLength)
                ? spline.Evaluate(range.Clamp(spline.FindParameterAtArcLength(range.Min, arcLength * .5, relativeAccuracy).Parameter))
                : curve.Evaluate(interval.Min);
            cancellationToken.ThrowIfCancellationRequested();
            return point.IsFinite ? (arcLength, point) : null;
        }

        static bool Positive(double value) => double.IsFinite(value) && value > 0;
    }
}
