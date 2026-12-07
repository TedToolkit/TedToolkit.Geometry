// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts closest_to_ray in solidcore-ops/src/curve.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Ops;

public static partial class CurveOperations
{
    /// <summary>Finds the closest point on a free curve to a forward ray.</summary>
    /// <param name="curve">A segment, circle, ellipse, polyline, or spatial spline record.</param>
    /// <param name="origin">The start of the ray, with finite components of magnitude at most 1e9.</param>
    /// <param name="direction">The ray direction, with finite components of magnitude at most 1e9 and squared length at least 1e-24.</param>
    /// <param name="tolerance">The finite positive model-space search tolerance.</param>
    /// <returns>The closest pair and distance, or null if the search finds no pair.</returns>
    /// <remarks>The search uses the whole record curve. Segment parameters are in [0, 1], circle and ellipse parameters are
    /// in radians over one full turn, polylines use their vertex indices, and splines use their active knot range.
    /// Curve input follows the native query's numeric and spline size limits. The distance is an estimate from the numerical search.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentException">The ray or curve record is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">The curve has no supported free spatial form.</exception>
    /// <exception cref="ArithmeticException">The query exceeds the available precision.</exception>
    public static CurveRayPointRecord? FindClosestPointToRay(CurveRecord curve, Coordinate3 origin, Coordinate3 direction,
        double tolerance = 1e-8)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (!FitsRayCoordinate(origin, 1e9))
            throw new ArgumentException("The ray origin exceeds the supported finite coordinate range.", nameof(origin));
        var rayDirection = ReadVector(direction);
        if (!FitsRayCoordinate(direction, 1e9) || rayDirection.LengthSquared < 1e-24)
            throw new ArgumentException("The ray direction exceeds the supported finite range or has no usable length.", nameof(direction));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        CheckRayQueryCurve(curve);
        var found = CurveConverter.ToKernel(curve).FindClosestPointToRay(Read(origin), rayDirection, tolerance);
        return found is { } pair ? new(pair.Parameter, Write(pair.Point), Write(pair.PointOnRay), pair.Distance) : null;
    }

    private const double MinimumRayCurveRadius = 1e-12;
    private const double MaximumRayCurveCoefficient = 1e12;

    private static void CheckRayQueryCurve(CurveRecord curve)
    {
        switch (curve)
        {
            case SurfaceIntersectionCurveRecord or CurveOnSurfaceRecord or UvCurveRecord:
                throw new NotSupportedException("The ray query requires a free spatial curve.");
            case SegmentRecord segment:
                if (segment.Start == segment.End)
                    throw new ArgumentException("The segment endpoints must be distinct.", nameof(curve));
                CheckRayCurvePoint(segment.Start);
                CheckRayCurvePoint(segment.End);
                break;
            case CircleRecord circle:
                CheckRayQueryFrame(circle.Center, circle.XAxis, circle.YAxis);
                CheckRayQueryRadius(circle.Radius);
                if (circle.Radius == MinimumRayCurveRadius)
                    throw new ArgumentException("The canonical circle radius must exceed 1e-12.", nameof(curve));
                break;
            case EllipseRecord ellipse:
                CheckRayQueryFrame(ellipse.Center, ellipse.XAxis, ellipse.YAxis);
                CheckRayQueryRadius(ellipse.XRadius);
                CheckRayQueryRadius(ellipse.YRadius);
                break;
            case PolylineRecord polyline:
                var points = polyline.Points.AsSpan();
                CheckRayCurveItemCount(points.Length);
                for (var i = 0; i < points.Length; i++)
                {
                    CheckRayCurvePoint(points[i]);
                    if (i > 0 && points[i - 1] == points[i])
                        throw new ArgumentException("Adjacent polyline points must be distinct.", nameof(curve));
                }
                break;
            case SplineCurveRecord spline:
                var cartesian = spline.Controls.AsSpan();
                var weights = spline.Weights.AsSpan();
                CheckRaySpline(spline.Degree, cartesian.Length, spline.Knots.AsSpan());
                if (!weights.IsEmpty && weights.Length != cartesian.Length)
                    throw new ArgumentException("Each rational control requires a weight.", nameof(curve));
                for (var i = 0; i < cartesian.Length; i++)
                {
                    var point = cartesian[i];
                    if (weights.IsEmpty)
                    {
                        CheckRayCurvePoint(point);
                        continue;
                    }
                    if (!(double.IsFinite(point.X) && double.IsFinite(point.Y) && double.IsFinite(point.Z)))
                        throw new ArgumentException("Each rational Cartesian control must be finite.", nameof(curve));
                    var weight = weights[i];
                    CheckRayCurveWeight(weight);
                    CheckRayCurvePoint(new(point.X * weight, point.Y * weight, point.Z * weight));
                }
                break;
            case HomogeneousSplineCurveRecord spline:
                var homogeneous = spline.Controls.AsSpan();
                CheckRaySpline(spline.Degree, homogeneous.Length, spline.Knots.AsSpan());
                foreach (var control in homogeneous)
                {
                    CheckRayCurveWeight(control.Weight);
                    CheckRayCurvePoint(control.Numerator);
                }
                break;
        }
    }

    private static void CheckRaySpline(int degree, int controls, ReadOnlySpan<double> knots)
    {
        CheckRayCurveItemCount(controls, knots.Length);
        if (degree is < 1 or > 16 || controls is < 2 or > 4096 || degree >= controls)
            throw new ArgumentException("The spline degree or control count exceeds the supported range.", "curve");
        var run = 1;
        for (var i = 0; i < knots.Length; i++)
        {
            if (!(Math.Abs(knots[i]) <= MaximumRayCurveCoefficient))
                throw new ArgumentException("A spline knot exceeds the supported finite range.", "curve");
            run = i > 0 && knots[i] == knots[i - 1] ? run + 1 : 1;
            if (run > degree + 1)
                throw new ArgumentException("A spline knot has multiplicity greater than the degree plus one.", "curve");
        }
    }

    private static void CheckRayCurveItemCount(int points, int knots = 0)
    {
        if (1L + points + knots > 4_000_000)
            throw new ArgumentException("The curve exceeds the supported input item count.", "curve");
    }

    private static void CheckRayQueryFrame(Coordinate3 center, Coordinate3 first, Coordinate3 second)
    {
        const double frameTolerance = 8 * 2.220446049250313e-16;
        CheckRayCurvePoint(center);
        CheckRayCurvePoint(first);
        CheckRayCurvePoint(second);
        var x = ReadVector(first);
        var y = ReadVector(second);
        if (Math.Abs(Math.Sqrt(x.LengthSquared) - 1) > frameTolerance ||
            Math.Abs(Math.Sqrt(y.LengthSquared) - 1) > frameTolerance || Math.Abs(x.Dot(y)) > frameTolerance)
            throw new ArgumentException("The conic axes must be unit and perpendicular.", "curve");
    }

    private static void CheckRayQueryRadius(double radius)
    {
        if (radius is not (>= MinimumRayCurveRadius and <= MaximumRayCurveCoefficient))
            throw new ArgumentException("The curve radius exceeds the supported finite range.", "curve");
    }

    private static void CheckRayCurveWeight(double weight)
    {
        if (weight is not (>= 1e-12 and <= MaximumRayCurveCoefficient))
            throw new ArgumentException("The rational weight exceeds the supported positive range.", "curve");
    }

    private static void CheckRayCurvePoint(Coordinate3 point)
    {
        if (!FitsRayCoordinate(point, MaximumRayCurveCoefficient))
            throw new ArgumentException("A curve point or numerator exceeds the supported finite range.", "curve");
    }

    private static bool FitsRayCoordinate(Coordinate3 value, double maximum) =>
        Math.Abs(value.X) <= maximum && Math.Abs(value.Y) <= maximum && Math.Abs(value.Z) <= maximum;
}
