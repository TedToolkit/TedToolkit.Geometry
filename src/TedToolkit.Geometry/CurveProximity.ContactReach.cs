// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the uncertainty region in intersect/curve_class/p1.rs.

namespace TedToolkit.Geometry;

public static partial class CurveProximity
{
    /// <summary>Checks whether a point can lie within the intersection uncertainty at a particular curve station.</summary>
    /// <param name="curve">The curve carrying the intersection.</param>
    /// <param name="parameter">The finite station within the curve's natural domain.</param>
    /// <param name="point">The finite spatial point to check.</param>
    /// <param name="alongTolerance">The finite nonnegative reach along the curve tangent, in model units.</param>
    /// <param name="acrossTolerance">The finite nonnegative reach across the tangent, in model units.</param>
    /// <param name="side">The one-sided tangent to use at a joint.</param>
    /// <returns>False when the point is proved outside the region. Otherwise true.</returns>
    /// <remarks>A stationary curve station uses a ball of radius <paramref name="alongTolerance"/>.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The station, point, or a tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The curve point cannot be evaluated in finite coordinates.</exception>
    public static bool MayContainIntersectionContact(ICurve3d curve, double parameter, Point3d point,
        double alongTolerance, double acrossTolerance, SplineKnotSide side = SplineKnotSide.Right)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (!(double.IsFinite(parameter) && parameter >= curve.DomainStart && parameter <= curve.DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        if (!point.IsFinite)
            throw new ArgumentOutOfRangeException(nameof(point));
        if (!(alongTolerance >= 0 && double.IsFinite(alongTolerance)))
            throw new ArgumentOutOfRangeException(nameof(alongTolerance));
        if (!(acrossTolerance >= 0 && double.IsFinite(acrossTolerance)))
            throw new ArgumentOutOfRangeException(nameof(acrossTolerance));

        var jet = curve.EvaluateJet(parameter, side);
        if (!jet.Position.IsFinite)
            throw new ArithmeticException("The curve station must have finite coordinates.");
        if (jet.Position == point)
            return true;

        var scale = Math.Max(point.MaximumMagnitude, jet.Position.MaximumMagnitude);
        var normalizedPoint = new Vector3d(point.X / scale, point.Y / scale, point.Z / scale);
        var normalizedStation = new Vector3d(jet.Position.X / scale, jet.Position.Y / scale, jet.Position.Z / scale);
        var gap = point.OffsetFrom(jet.Position);
        var offset = gap.IsFinite ? gap.Divide(scale) : normalizedPoint.Subtract(normalizedStation);
        var slack = CertifiedGeometry.Gamma(8) * (normalizedPoint.Length + normalizedStation.Length);
        if (!jet.FirstDerivative.TryNormalizeDirection(out var tangent))
            return offset.Length - slack <= alongTolerance / scale;

        // The cross product retains a small perpendicular component beside a much larger axial one.
        return Math.Abs(offset.Dot(tangent)) - slack <= alongTolerance / scale &&
            offset.Cross(tangent).Length - slack <= acrossTolerance / scale;
    }
}
