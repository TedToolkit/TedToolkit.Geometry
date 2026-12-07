// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the edit-point fitting in SolidCore's nurbs/crv_fit/end_directions.rs and periodic_uniform in nurbs/knots.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Interpolates edit points at chord-length parameters and certifies the point residuals.</summary>
    /// <param name="points">At least two finite points in order, with no identical consecutive points.</param>
    /// <param name="degree">The degree, at most 17 and below the total number of point and direction conditions.</param>
    /// <param name="startDirection">An optional tangent direction toward increasing parameter at the start.</param>
    /// <param name="endDirection">An optional tangent direction toward increasing parameter at the end.</param>
    /// <returns>The clamped curve on [0, 1] and its certified deviation from the edit points at their parameters.</returns>
    /// <remarks>Each supplied direction requires degree two or higher. Its derivative is scaled to the length of the data polygon.</remarks>
    /// <exception cref="ArgumentException">The points, degree, or a direction are invalid.</exception>
    /// <exception cref="ArithmeticException">The sample spacing, solve, or certificate exceeds the available precision.</exception>
    public static (BSplineCurve Curve, double DeviationBound) InterpolateEditPoints(ReadOnlySpan<Point3d> points,
        int degree, Vector3d? startDirection = null, Vector3d? endDirection = null)
    {
        ArgumentOutOfRangeException.ThrowIfGreaterThan(degree, MaximumDeviationDegree);
        Span<Vector3d> start = stackalloc Vector3d[startDirection.HasValue ? 1 : 0];
        Span<Vector3d> end = stackalloc Vector3d[endDirection.HasValue ? 1 : 0];
        if (startDirection is { } s)
            start[0] = s;
        if (endDirection is { } e)
            end[0] = e;
        ValidateInterpolation(points, degree, start, end);

        var parameters = GetInterpolationParameters(points, SplineInterpolationParameterization.ChordLength, minimumChordLength: 0);
        var length = GetSamplePolygonLength(points);
        if (points.Length > 2 && length <= 1e-12)
            throw new ArithmeticException("The chord parameters are unresolved at the fitting tolerance.");
        if (!start.IsEmpty)
            start[0] = ScaleEditPointDirection(start[0], length, nameof(startDirection));
        if (!end.IsEmpty)
            end[0] = ScaleEditPointDirection(end[0], length, nameof(endDirection));

        var knots = AverageInterpolationKnots(parameters, degree, start.Length, end.Length);
        var fit = SolveInterpolatingCurve(points, parameters, knots, degree, start, end, degree);
        return (fit, fit.GetCertifiedInterpolationBound(parameters, points));
    }

    /// <summary>Determines the direction in which an interpolating curve can meet an endpoint plane normally.</summary>
    /// <param name="points">The finite edit points in traversal order.</param>
    /// <param name="normal">The finite, nonzero normal to the plane through the endpoint.</param>
    /// <param name="end">The endpoint where the plane is imposed.</param>
    /// <param name="tolerance">The finite positive model distance used to determine which side the data occupy.</param>
    /// <returns>The unit direction toward increasing parameter, or null when every point is within tolerance of the plane.</returns>
    /// <exception cref="ArgumentException">The data, normal, endpoint, tolerance, or a signed distance is invalid.</exception>
    public static Vector3d? GetEditPointDirectionNormalToPlane(ReadOnlySpan<Point3d> points, Vector3d normal,
        CurveEnd end, double tolerance = Brep.DefaultTolerance)
    {
        if (points.IsEmpty)
            throw new ArgumentException("The plane needs an endpoint.", nameof(points));
        if (!normal.TryNormalizeDirection(out var unit))
            throw new ArgumentException("The plane normal must be finite and nonzero.", nameof(normal));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (end is not (CurveEnd.Start or CurveEnd.End))
            throw new ArgumentOutOfRangeException(nameof(end));

        var atEnd = end == CurveEnd.End;
        var origin = atEnd ? points[^1] : points[0];
        var firstOff = 0d;
        for (var i = 0; i < points.Length; i++)
        {
            var point = points[atEnd ? points.Length - 1 - i : i];
            var offset = point.OffsetFrom(origin).Dot(unit);
            if (!double.IsFinite(offset))
                throw new ArgumentException("The signed distances to the endpoint plane must be finite.", nameof(points));
            if (firstOff == 0 && Math.Abs(offset) > tolerance)
                firstOff = offset;
        }
        return firstOff == 0 ? null : unit.Scale((firstOff > 0) == atEnd ? -1 : 1);
    }

    /// <summary>Creates a uniform periodic spline on [0, 1] from a closed control polygon.</summary>
    /// <param name="points">At least three finite control points, ordered around the polygon.</param>
    /// <param name="degree">The degree, from one through 17 and below the number of points.</param>
    /// <returns>The curve with the first degree controls repeated across the seam.</returns>
    /// <exception cref="ArgumentException">The controls or degree are invalid.</exception>
    public static BSplineCurve CreatePeriodicFromControlPoints(ReadOnlySpan<Point3d> points, int degree)
    {
        if (points.Length < 3)
            throw new ArgumentException("A periodic control polygon requires at least three points.", nameof(points));
        if (degree < 1 || degree >= points.Length || degree > MaximumDeviationDegree)
            throw new ArgumentOutOfRangeException(nameof(degree));
        if (points.Length > Array.MaxLength - (2 * degree + 1))
            throw new ArgumentException("The periodic knot vector exceeds the supported size.", nameof(points));

        var wrapped = new Point3d[points.Length + degree];
        points.CopyTo(wrapped);
        points[..degree].CopyTo(wrapped.AsSpan(points.Length));
        var knots = new double[points.Length + 2 * degree + 1];
        for (var i = 0; i < knots.Length; i++)
            knots[i] = (i - degree) / (double)points.Length;
        return CreateUnclamped(degree, wrapped, knots);
    }

    private static Vector3d ScaleEditPointDirection(Vector3d direction, double polygonLength, string argument)
    {
        var length = Math.Sqrt(direction.LengthSquared);
        if (!(length > 0 && double.IsFinite(length)))
            throw new ArgumentException("The tangent direction must have a finite nonzero length.", argument);
        return direction.Scale(polygonLength / length);
    }
}
