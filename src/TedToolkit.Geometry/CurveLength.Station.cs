// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the directed station enclosure in SolidCore's curve/arc_length_enclosure.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>A parameter and its certified arc-length station bounds.</summary>
/// <param name="Parameter">The representative parameter.</param>
/// <param name="ParameterBounds">The interval enclosing the target parameter, or the endpoint when travel goes past it.</param>
/// <param name="ErrorBound">The upper bound in model units, including position evaluation rounding.</param>
/// <param name="PastEnd">True when the requested distance provably exceeds the available curve length.</param>
public readonly record struct CurveLengthStation(double Parameter, ParameterInterval ParameterBounds, double ErrorBound, bool PastEnd);

public static partial class CurveLength
{
    /// <summary>Encloses the parameter reached by traveling a signed arc length in a bounded interval.</summary>
    /// <param name="curve">The spatial curve in its original parameter chart.</param>
    /// <param name="interval">The finite interval in which to search.</param>
    /// <param name="start">The initial parameter within the interval.</param>
    /// <param name="distance">The finite distance to travel. Negative values move toward lower parameters.</param>
    /// <param name="accuracy">The finite positive limit on the returned error bound, in model units.</param>
    /// <param name="station">The enclosed station on success.</param>
    /// <param name="cancellationToken">Cancels the length proofs or parameter search.</param>
    /// <returns>True when the available curve length and the returned error bound can be certified.</returns>
    /// <remarks>At an overrun, the returned bound measures endpoint evaluation rounding. Length excludes positional jumps.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The search interval, start, distance or accuracy is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryEncloseParameterAtLength(this ICurve3d curve, ParameterInterval interval, double start, double distance,
        double accuracy, out CurveLengthStation station, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (!(curve.DomainStart <= interval.Min && interval.Min <= interval.Max && interval.Max <= curve.DomainEnd &&
              double.IsFinite(interval.Min) && double.IsFinite(interval.Max) && double.IsFinite(interval.Length)))
            throw new ArgumentOutOfRangeException(nameof(interval));
        if (!interval.Contains(start))
            throw new ArgumentOutOfRangeException(nameof(start));
        if (!double.IsFinite(distance))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (!(accuracy > 0 && double.IsFinite(accuracy)))
            throw new ArgumentOutOfRangeException(nameof(accuracy));
        station = default;
        cancellationToken.ThrowIfCancellationRequested();

        var end = distance < 0 ? interval.Min : interval.Max;
        var target = Math.Abs(distance);
        try
        {
            if (target == 0 || end == start)
                return Finish(start, start, 0, target > 0, out station);
            var share = accuracy / 8;
            if (!(share > 0) || !TryReadStationLength(curve, start, end, share, cancellationToken, out var whole))
                return false;
            if (target > whole.Upper)
                return Finish(end, end, 0, past: true, out station);

            var prefixes = new Dictionary<double, CurveLengthBounds> { [start] = default, [end] = whole };
            if (!FindLimit(upper: true, out var near) || !FindLimit(upper: false, out var far))
                return false;
            var middle = double.Lerp(near, far, .5);
            if (!TryReadStationLength(curve, near, middle, share, cancellationToken, out var first) ||
                !TryReadStationLength(curve, middle, far, share, cancellationToken, out var second))
                return false;
            return Finish(near, far, Math.Max(first.Upper, second.Upper), past: false, out station);

            bool FindLimit(bool upper, out double parameter)
            {
                var nearSide = start;
                var farSide = end;
                var lowerLength = 0d;
                var higherLength = upper ? whole.Upper : whole.Lower;
                if (upper && higherLength <= target)
                {
                    parameter = farSide;
                    return true;
                }
                while (higherLength - lowerLength > share)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var sample = double.Lerp(nearSide, farSide, .5);
                    if (sample == nearSide || sample == farSide)
                    {
                        parameter = default;
                        return false;
                    }
                    if (!prefixes.TryGetValue(sample, out var prefix))
                    {
                        if (!TryReadStationLength(curve, start, sample, share, cancellationToken, out prefix))
                        {
                            parameter = default;
                            return false;
                        }
                        prefixes.Add(sample, prefix);
                    }
                    var length = upper ? prefix.Upper : prefix.Lower;
                    if (length < target || upper && length == target)
                    {
                        nearSide = sample;
                        lowerLength = length;
                    }
                    else
                    {
                        farSide = sample;
                        higherLength = length;
                    }
                }
                parameter = upper ? nearSide : farSide;
                return true;
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }

        bool Finish(double near, double far, double displacement, bool past, out CurveLengthStation result)
        {
            result = default;
            var parameter = double.Lerp(near, far, .5);
            if (!CertifiedCurveSegments.TryGetPoint(curve, parameter, SplineKnotSide.Right, out var exact))
                return false;
            var rounding = (exact - new RoundedVector3d(curve.Evaluate(parameter))).ScaledLength().High;
            var bound = ((RoundedInterval)displacement + rounding).High;
            if (!(bound <= accuracy))
                return false;
            result = new(parameter, new(near, far), bound, past);
            return true;
        }
    }

    internal static bool TryReadStationLength(ICurve3d curve, double first, double last, double width,
        CancellationToken cancellationToken, out CurveLengthBounds bounds)
    {
        bounds = default;
        if (first == last)
            return true;
        var interval = new ParameterInterval(first, last);
        var parameterLength = (RoundedInterval)interval.Max - interval.Min;
        var analytic = curve switch
        {
            LineSegment3d line => (new RoundedVector3d(line.End) - new RoundedVector3d(line.Start)).ScaledLength() * parameterLength,
            Line3d line => new RoundedVector3d(line.Direction).ScaledLength() * parameterLength,
            Circle3d circle => parameterLength * circle.Radius,
            CircularArc3d arc => parameterLength * arc.Circle.Radius,
            _ => (RoundedInterval?)null,
        };
        if (analytic is { } length && double.IsFinite(length.High))
        {
            bounds = new(Math.Max(0, length.Low), length.High);
            return true;
        }
        return ReadLengthBounds(curve, interval, width, out bounds, cancellationToken) != LengthBoundsStatus.Unavailable;
    }
}
