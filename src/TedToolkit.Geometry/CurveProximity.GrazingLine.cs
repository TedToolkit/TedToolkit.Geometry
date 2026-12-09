// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/surface/plane/p1.rs::is_grazing_intersection.

namespace TedToolkit.Geometry;

public static partial class CurveProximity
{
    private const double GrazingSquaredZero = 1e-24;

    /// <summary>Classifies grazing between a regular curve and a straight line at a supplied curve parameter.</summary>
    /// <param name="curve">The curve supplying the position and first two derivatives.</param>
    /// <param name="parameter">A finite parameter in the curve's natural domain.</param>
    /// <param name="line">The reference line with finite coordinates and a nonzero direction.</param>
    /// <returns>True for a graze, false for other regular geometry, or null when the station or derivatives are unavailable.</returns>
    /// <remarks>
    /// The caller supplies the intersection station. The tangent angle must be strictly below 0.0001 degrees
    /// in either sense, and the squared cross product of the unnormalized first and second derivatives
    /// must exceed 1e-24. An interior joint uses the lower parameter span. A domain endpoint uses its in-domain span.
    /// </remarks>
    /// <exception cref="ArgumentNullException"><paramref name="curve"/> is null.</exception>
    public static bool? IsGrazingLineAt(ICurve3d curve, double parameter, Line3d line)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (!double.IsFinite(parameter) || !(parameter >= curve.DomainStart && parameter <= curve.DomainEnd) ||
            !IsUsableGrazingLine(line, out var lineSquared) || ReadGrazingJet(curve, parameter, extrapolate: false) is not { } jet)
            return null;

        var regularSpeed = GrazingReplacementSpeed(jet.Position);
        if (!(jet.FirstDerivative.LengthSquared >= regularSpeed * regularSpeed))
            return null;
        return ClassifyGrazing(jet.FirstDerivative, jet.SecondDerivative, line.Direction, lineSquared);
    }

    /// <summary>Classifies a spline station using the native end-span and low-speed tangent rules.</summary>
    /// <param name="curve">The spline supplying the position and first two derivatives.</param>
    /// <param name="parameter">A finite parameter at the intersection supplied by the caller.</param>
    /// <param name="line">The reference line with finite coordinates and a nonzero direction.</param>
    /// <param name="extrapolate">True to continue the end span outside the natural domain. False to clamp the parameter to that domain.</param>
    /// <returns>True for a graze, false for other measurable geometry, or null when the station or derivatives are unavailable.</returns>
    /// <remarks>
    /// An interior joint uses the lower parameter span. At low speed, a sufficiently large second derivative supplies
    /// the tangent direction. The same angular and derivative cross-product thresholds apply as for a regular station.
    /// </remarks>
    /// <exception cref="ArgumentNullException"><paramref name="curve"/> is null.</exception>
    public static bool? IsGrazingLineAt(BSplineCurve curve, double parameter, Line3d line, bool extrapolate)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (!double.IsFinite(parameter) || !IsUsableGrazingLine(line, out var lineSquared))
            return null;

        var station = extrapolate ? parameter : Math.Clamp(parameter, curve.DomainStart, curve.DomainEnd);
        if (ReadGrazingJet(curve, station, extrapolate) is not { } jet)
            return null;

        var tangent = jet.FirstDerivative;
        var replacementSpeed = GrazingReplacementSpeed(jet.Position);
        if (tangent.LengthSquared < replacementSpeed * replacementSpeed)
        {
            var secondLength = Math.Sqrt(jet.SecondDerivative.LengthSquared);
            if (!double.IsFinite(secondLength))
                return null;
            if (secondLength > replacementSpeed)
            {
                var midpoint = (curve.DomainStart + curve.DomainEnd) * .5;
                var signedSpeed = station > midpoint ? -replacementSpeed : replacementSpeed;
                tangent = jet.SecondDerivative.Scale(signedSpeed / secondLength);
            }
        }

        return ClassifyGrazing(tangent, jet.SecondDerivative, line.Direction, lineSquared);
    }

    private static bool IsUsableGrazingLine(Line3d line, out double directionSquared)
    {
        directionSquared = line.Direction.LengthSquared;
        return line.Origin.IsFinite && directionSquared > GrazingSquaredZero && double.IsFinite(directionSquared);
    }

    private static double GrazingReplacementSpeed(Point3d point) =>
        1.1 * (1e-12 * (1 + point.MaximumMagnitude));

    private static CurveDerivatives3d? ReadGrazingJet(ICurve3d curve, double parameter, bool extrapolate)
    {
        CurveDerivatives3d jet;
        try
        {
            if (curve is BSplineCurve spline)
            {
                Span<Vector3d> derivatives = stackalloc Vector3d[2];
                var point = spline.EvaluateDerivatives(parameter, derivatives, SplineKnotSide.Left, extrapolate);
                jet = new(point, derivatives[0], derivatives[1]);
            }
            else
                jet = curve.EvaluateJet(parameter, SplineKnotSide.Left);
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException)
        {
            return null;
        }

        return jet.Position.IsFinite && jet.FirstDerivative.IsFinite && jet.SecondDerivative.IsFinite ? jet : null;
    }

    private static bool? ClassifyGrazing(Vector3d first, Vector3d second, Vector3d direction, double lineSquared)
    {
        const double angleTolerance = 1e-4 * (Math.PI / 180);
        var firstSquared = first.LengthSquared;
        if (!double.IsFinite(firstSquared))
            return null;
        if (firstSquared <= GrazingSquaredZero)
            return false;

        var dot = first.Dot(direction);
        var cosineSquared = dot * dot / firstSquared / lineSquared;
        if (!double.IsFinite(cosineSquared))
            return null;
        if (cosineSquared < .81)
            return false;

        var sineSquared = first.Cross(direction).LengthSquared / firstSquared / lineSquared;
        var angle = Math.Asin(Math.Sqrt(sineSquared));
        if (dot < 0)
            // The native comparison measures the antiparallel angle from pi.
            angle = Math.PI - (Math.PI - angle);
        if (!double.IsFinite(angle))
            return null;
        if (angle >= angleTolerance)
            return false;

        var derivativeCrossSquared = first.Cross(second).LengthSquared;
        return double.IsFinite(derivativeCrossSquared) ? derivativeCrossSquared > GrazingSquaredZero : null;
    }
}
