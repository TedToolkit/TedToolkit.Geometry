// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts curve/plane_of.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

/// <summary>A common plane and a uniform upper bound on the distance of the curves from it.</summary>
/// <param name="Plane">The plane through the first hull point with a unit normal.</param>
/// <param name="MaximumDeviation">The proved upper bound on perpendicular distance in model units.</param>
public readonly record struct CurvePlaneCertificate(Plane3d Plane, double MaximumDeviation);

/// <summary>Certifies whether bounded curves lie in a common plane.</summary>
public static partial class CurvePlanarity
{
    /// <summary>Finds the plane of a set of curves and bounds their distance from it.</summary>
    /// <param name="curves">Segments, polylines, splines with positive weights, or conics, including conic arcs.</param>
    /// <param name="maximumDeviation">The finite positive tolerance in model units.</param>
    /// <param name="certificate">The plane and deviation bound on success.</param>
    /// <returns>True when the curves span a plane and their entire hulls lie within the tolerance.</returns>
    /// <remarks>For a conic arc the certificate also covers its whole conic.</remarks>
    /// <exception cref="ArgumentException">The input is empty or a coordinate or weight is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">A curve has no supported control hull.</exception>
    /// <exception cref="ArithmeticException">The geometry cannot be enclosed at double precision.</exception>
    public static bool TryGetPlane(ReadOnlySpan<ICurve3d> curves, double maximumDeviation, out CurvePlaneCertificate certificate)
    {
        certificate = default;
        if (curves.IsEmpty)
            throw new ArgumentException("At least one curve is required.", nameof(curves));
        if (!(maximumDeviation > 0 && double.IsFinite(maximumDeviation)))
            throw new ArgumentOutOfRangeException(nameof(maximumDeviation));
        var hull = new List<HullPoint>();
        foreach (var curve in curves)
            ReadHull(curve, hull);
        if (hull.Count == 0)
            return false;

        var origin = hull[0].Point;
        var chord = default(Vector3d);
        var reach = 0d;
        foreach (var entry in hull)
        {
            var delta = entry.Point.OffsetFrom(origin);
            var length = delta.Length;
            if (!double.IsFinite(length))
                throw new ArithmeticException("The curve hull's chord exceeds the finite range.");
            if (length >= reach)
                (chord, reach) = (delta, length);
        }
        if (reach <= maximumDeviation)
            return false;

        var normalVector = default(Vector3d);
        var spread = 0d;
        foreach (var entry in hull)
        {
            var cross = chord.Cross(entry.Point.OffsetFrom(origin));
            var length = cross.Length;
            if (!double.IsFinite(length))
                throw new ArithmeticException("The curve hull's normal exceeds the finite range.");
            if (length >= spread)
                (normalVector, spread) = (cross, length);
        }
        if (spread / reach <= maximumDeviation || spread < Line3d.EffectiveZero ||
            !normalVector.TryGetLengthAndDirection(out _, out var normal))
            return false;

        var deviation = 0d;
        var normalLength = new RoundedVector3d(normal).Length();
        foreach (var entry in hull)
        {
            var point = entry.Enclosure;
            var d = point.X.TightSubtract(origin.X).TightMultiply(normal.X)
                .TightAdd(point.Y.TightSubtract(origin.Y).TightMultiply(normal.Y))
                .TightAdd(point.Z.TightSubtract(origin.Z).TightMultiply(normal.Z));
            var upper = ((Interval)d.Magnitude).TightDivide(normalLength).High;
            if (!double.IsFinite(upper))
                throw new ArithmeticException("The curve hull's plane distance exceeds the finite range.");
            deviation = Math.Max(deviation, upper);
        }
        if (deviation > maximumDeviation)
            return false;
        certificate = new(new(origin, normal), deviation);
        return true;
    }

    private static void ReadHull(ICurve3d curve, List<HullPoint> hull)
    {
        ArgumentNullException.ThrowIfNull(curve);
        switch (curve)
        {
            case LineSegment3d segment:
                Add(segment.Start);
                Add(segment.End);
                break;
            case Polyline3d polyline:
                foreach (var point in polyline.Points)
                    Add(point);
                break;
            case BSplineCurve spline:
                foreach (var point in spline.ControlPoints)
                    Add(point);
                break;
            case HomogeneousBSplineCurve spline:
                foreach (var control in spline.ControlPoints)
                {
                    var weight = control.Weight;
                    if (!(weight > 0 && double.IsFinite(weight)))
                        throw new ArgumentException("Curve plane certification requires positive weights.", nameof(curve));
                    var p = control.Numerator;
                    var real = p.Divide(weight).AsPoint();
                    var enclosure = new RoundedVector3d(((Interval)p.X).TightDivide(weight),
                        ((Interval)p.Y).TightDivide(weight), ((Interval)p.Z).TightDivide(weight));
                    Add(real, enclosure);
                }
                break;
            case Circle3d circle:
                AddCorners(circle.Frame, circle.Radius, circle.Radius);
                break;
            case CircularArc3d arc:
                AddCorners(arc.Circle.Frame, arc.Circle.Radius, arc.Circle.Radius);
                break;
            case Ellipse3d ellipse:
                AddCorners(ellipse.Frame, ellipse.XRadius, ellipse.YRadius);
                break;
            case EllipticalArc3d arc:
                AddCorners(arc.Ellipse.Frame, arc.Ellipse.XRadius, arc.Ellipse.YRadius);
                break;
            default:
                throw new NotSupportedException($"A control hull is unavailable for {curve.GetType().Name}.");
        }

        void Add(Point3d point, RoundedVector3d? enclosure = null)
        {
            if (!point.IsFinite)
                throw new ArgumentException("Curve hull coordinates must be finite.", nameof(curve));
            var bounds = enclosure ?? new RoundedVector3d(point);
            if (!bounds.IsFinite)
                throw new ArithmeticException("A curve hull point cannot be enclosed.");
            hull.Add(new(point, bounds));
        }

        void AddCorners(Frame3d frame, double radiusX, double radiusY)
        {
            var origin = new RoundedVector3d(frame.Origin);
            var x = new RoundedVector3d(frame.XAxis) * radiusX;
            var y = new RoundedVector3d(frame.YAxis) * radiusY;
            var a = frame.XAxis.Scale(radiusX);
            var b = frame.YAxis.Scale(radiusY);
            var plus = frame.Origin.Along(a, 1);
            var minus = frame.Origin.Along(a, -1);
            Add(plus.Along(b, 1), origin + x + y);
            Add(plus.Along(b, -1), origin + x - y);
            Add(minus.Along(b, 1), origin - x + y);
            Add(minus.Along(b, -1), origin - x - y);
        }
    }

    private readonly record struct HullPoint(Point3d Point, RoundedVector3d Enclosure);
}
