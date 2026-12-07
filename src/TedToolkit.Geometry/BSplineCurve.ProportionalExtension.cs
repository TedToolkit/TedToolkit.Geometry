// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's nurbs/crv_proportion.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Lengthens the spline by sliding each control point along its continued control polygon.</summary>
    /// <param name="distance">The finite positive increase in arc length, in model units.</param>
    /// <param name="end">The endpoint to move.</param>
    /// <param name="extended">The lengthened spline on success.</param>
    /// <param name="lengthBounds">Outward bounds on the new arc length on success.</param>
    /// <param name="cancellationToken">Cancels the search or the length certificate.</param>
    /// <returns>True when the growth is certified within one ten-millionth of the requested distance.</returns>
    /// <remarks>
    /// The other end's control point stays fixed. Each control keeps its fraction of cumulative chord length on the continued polygon.
    /// The original knot vector, degree, and weights are preserved, and the shape changes across the existing domain.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The distance or end is invalid.</exception>
    /// <exception cref="InvalidOperationException">The control polygon has zero length.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryExtendKeepingProportion(double distance, CurveEnd end, [NotNullWhen(true)] out BSplineCurve? extended,
        out CurveLengthBounds lengthBounds, CancellationToken cancellationToken = default)
    {
        if (!(distance > 0 && double.IsFinite(distance)))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (end is not (CurveEnd.Start or CurveEnd.End))
            throw new ArgumentOutOfRangeException(nameof(end));
        cancellationToken.ThrowIfCancellationRequested();
        extended = null;
        lengthBounds = default;

        var fromEnd = end == CurveEnd.Start;
        var points = _controlPoints.ToArray();
        if (fromEnd)
            Array.Reverse(points);
        var chord = new double[points.Length];
        var total = new CompensatedSum();
        var direction = default(Vector3d);
        for (var i = 1; i < points.Length; i++)
        {
            var leg = points[i].OffsetFrom(points[i - 1]);
            if (!leg.IsFinite)
                return false;
            if (leg.TryGetLengthAndDirection(out var legLength, out var tangent))
            {
                total.Add(legLength);
                direction = tangent;
            }
            chord[i] = total.Value;
            if (!double.IsFinite(chord[i]))
                return false;
        }
        if (chord[^1] == 0)
            throw new InvalidOperationException("A constant control polygon cannot be lengthened proportionally.");

        var margin = distance * 1e-7;
        var width = margin * .25;
        var domain = new ParameterInterval(DomainStart, DomainEnd);
        if (!(margin / 64 > 0) || !this.TryGetLengthBounds(domain, width, out var old, cancellationToken))
            return false;
        var oldCenter = double.Lerp(old.Lower, old.Upper, .5);
        var acceptedGrowth = new RoundedInterval(((RoundedInterval)distance - margin).High, ((RoundedInterval)distance + margin).Low);
        var lower = 0d;
        var lowerError = -distance;
        var upper = distance;
        var upperError = 0d;
        var sameSide = 0;
        var doublings = 0;
        var steps = 0;
        var bracketed = false;
        var stretch = distance;
        while (double.IsFinite(stretch))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (MakeCandidate(stretch) is not { } candidate)
                return false;
            double error;
            try
            {
                error = (candidate.MeasureArcLengthAbsolute(domain, margin / 64) - oldCenter) - distance;
            }
            catch (ArithmeticException)
            {
                return false;
            }
            if (!double.IsFinite(error))
                return false;
            if (Math.Abs(error) <= margin * .125 &&
                candidate.TryGetLengthBounds(domain, width, out var measured, cancellationToken))
            {
                var growth = new RoundedInterval(measured.Lower, measured.Upper) - new RoundedInterval(old.Lower, old.Upper);
                if (acceptedGrowth.Low <= growth.Low && growth.High <= acceptedGrowth.High)
                {
                    extended = candidate;
                    lengthBounds = measured;
                    return true;
                }
            }

            // A hook can shorten the curve at small stretches. Bracket a crossing before refining it.
            if (!bracketed && error < 0)
            {
                if (doublings++ == 64)
                    break;
                (lower, lowerError) = (stretch, error);
                stretch *= 2;
                continue;
            }

            if (error < 0)
            {
                (lower, lowerError) = (stretch, error);
                if (sameSide == -1)
                    upperError *= .5;
                sameSide = -1;
            }
            else
            {
                (upper, upperError) = (stretch, error);
                if (sameSide == 1)
                    lowerError *= .5;
                sameSide = 1;
            }
            bracketed = true;
            if (steps++ == 60)
                break;
            var shortfall = ScaledNumber.From(-lowerError);
            var fraction = shortfall.Divide(shortfall.Add(ScaledNumber.From(upperError))).ToDouble();
            var next = double.Lerp(lower, upper, fraction);
            if (!(lower < next && next < upper))
                next = double.Lerp(lower, upper, .5);
            if (!(lower < next && next < upper))
                break;
            stretch = next;
        }
        return false;

        BSplineCurve? MakeCandidate(double added)
        {
            var moved = new Point3d[points.Length];
            moved[0] = points[0];
            var leg = 1;
            for (var i = 1; i < moved.Length; i++)
            {
                var growth = (chord[i] / chord[^1]) * added;
                var pastEnd = growth - (chord[^1] - chord[i]);
                if (pastEnd >= 0)
                {
                    moved[i] = points[^1].Along(direction, pastEnd);
                }
                else
                {
                    var site = chord[i] + growth;
                    while (leg < chord.Length - 1 && site > chord[leg])
                        leg++;
                    var legWidth = chord[leg] - chord[leg - 1];
                    var part = legWidth == 0 ? 0 : Math.Clamp((site - chord[leg - 1]) / legWidth, 0, 1);
                    var a = points[leg - 1];
                    var b = points[leg];
                    moved[i] = new(double.Lerp(a.X, b.X, part), double.Lerp(a.Y, b.Y, part), double.Lerp(a.Z, b.Z, part));
                }
                if (!moved[i].IsFinite)
                    return null;
            }
            if (fromEnd)
                Array.Reverse(moved);
            return FromControlNet(Degree, moved, _knots, _weights);
        }
    }
}
