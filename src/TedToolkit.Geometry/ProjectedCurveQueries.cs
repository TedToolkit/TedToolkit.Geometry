// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep/p1.rs::find_side_of_curve, including the open-end projection rule.

namespace TedToolkit.Geometry;

/// <summary>The side of an oriented curve as seen from the positive end of the projection axis.</summary>
public enum ProjectedCurveSide
{
    /// <summary>The point is to the left of the curve tangent.</summary>
    Left = -1,
    /// <summary>The point is to the right of the curve tangent.</summary>
    Right = 1,
}

/// <summary>Queries oriented curves in a parallel view.</summary>
public static class ProjectedCurveQueries
{
    /// <summary>Finds the side of the closest projected curve point.</summary>
    /// <param name="curve">The bounded oriented curve in increasing parameter order.</param>
    /// <param name="point">The finite position to classify.</param>
    /// <param name="direction">The finite, nonzero viewing axis pointing toward the observer.</param>
    /// <param name="tolerance">The positive finite model distance used for the projected curve and tangent.</param>
    /// <returns>The viewed side, or null for a point on the curve, beyond an open end, or with no resolved side.</returns>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentException">The point or direction is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The curve domain or tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">The bounded curve cannot be represented by the spline solver.</exception>
    /// <exception cref="ArithmeticException">The projection cannot be evaluated at the available precision.</exception>
    public static ProjectedCurveSide? ClassifyProjectedSide(this ICurve3d curve, Point3d point, Vector3d direction,
        double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (!point.IsFinite)
            throw new ArgumentException("A finite point is required.", nameof(point));
        if (!direction.TryNormalizeDirection(out var unit))
            throw new ArgumentException("A finite nonzero axis is required.", nameof(direction));
        return FindProjectedSide(ReadCurve(curve, tolerance), point, unit, tolerance);
    }

    internal static BSplineCurve ReadCurve(ICurve3d curve, double tolerance)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var domain = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        if (!(curve.DomainEnd > curve.DomainStart && domain.IsBounded && double.IsFinite(domain.Length)))
            throw new ArgumentOutOfRangeException(nameof(curve), "A finite increasing curve domain is required.");
        return BrepCurveGeometry.ToBoundedSpline(curve, domain, tolerance);
    }

    internal static ProjectedCurveSide? FindProjectedSide(BSplineCurve curve, Point3d point, Vector3d axis, double tolerance)
    {
        var projection = PlaneProjection3d.Parallel(point, axis);
        var hits = curve.SolveProjectedPoint(point, projection, new(SingleResult: true));
        if (hits.Length != 1 || hits[0].IsRange)
            return null;
        var hit = hits[0];
        var parameter = hit.Parameters.Min;
        var (foot, derivative) = curve.EvaluateWithDerivative(parameter, hit.Side);
        var offset = ProjectOffset(point.OffsetFrom(foot), axis);
        var tangent = ProjectOffset(derivative, axis);
        if (offset.Length < tolerance || tangent.Length < tolerance ||
            !offset.TryNormalizeDirection(out var away) || !tangent.TryNormalizeDirection(out var along))
            return null;

        var domain = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        const double roundoff = 64 * 2.220446049250313e-16;
        var nearEnd = Math.Abs(parameter - domain.Min) <= roundoff * (1 + Math.Abs(domain.Min)) ||
            Math.Abs(parameter - domain.Max) <= roundoff * (1 + Math.Abs(domain.Max));
        if (nearEnd && Math.Abs(away.Dot(along)) > 1e-8)
        {
            var start = curve.Evaluate(domain.Min);
            var end = curve.Evaluate(domain.Max, SplineKnotSide.Left);
            if (end.OffsetFrom(start).Length > roundoff * Math.Max(1, Math.Max(start.MaximumMagnitude, end.MaximumMagnitude)))
                return null;
        }
        var turn = along.Cross(away).Dot(axis);
        return Math.Abs(turn) <= roundoff ? null : turn > 0 ? ProjectedCurveSide.Left : ProjectedCurveSide.Right;
    }

    internal static Vector3d ProjectOffset(Vector3d offset, Vector3d axis) =>
        offset.Subtract(axis.Scale(offset.Dot(axis)));
}
