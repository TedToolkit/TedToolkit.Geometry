// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's primitive/api_curve_ops.rs dispatch and curve/ellipse/p1.rs circular offset. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>Constructs signed offsets of spatial curves.</summary>
public static class CurveOffsets
{
    /// <summary>Creates a single signed offset using a reference normal inferred from the input curve.</summary>
    /// <param name="curve">A bounded line segment, circle, circular arc, ellipse, or Cartesian B-spline.</param>
    /// <param name="distance">The finite distance, positive toward the tangent crossed with the reference normal.</param>
    /// <param name="tolerance">The positive finite fitting tolerance. A circular result within this distance of zero radius collapses to its center.</param>
    /// <returns>The offset geometry and its largest sampled deviation. Noncircular ellipses return fitted splines.</returns>
    /// <remarks>
    /// Straight curves use the world Z normal, or Y when the direction is parallel to Z within 1e-12.
    /// B-spline offsets require tangent continuity and can retain self-intersections.
    /// A spline fit can exceed tolerance when it reaches a minimum-width span.
    /// </remarks>
    /// <exception cref="ArgumentException">A line segment or ellipse is invalid, or the distance or tolerance is invalid.</exception>
    /// <exception cref="InvalidOperationException">The circle would have negative radius outside tolerance or the spline has a tangent discontinuity.</exception>
    /// <exception cref="ArithmeticException">The geometry or fit cannot be represented.</exception>
    /// <exception cref="NotSupportedException">The supplied curve kind does not support this offset operation.</exception>
    public static (ICurve3d Curve, double MaximumSampledDeviation) CreateSimple(
        ICurve3d curve, double distance, double tolerance = .001)
    {
        ArgumentNullException.ThrowIfNull(curve);
        ValidateOffset(distance, tolerance);

        return curve switch
        {
            LineSegment3d segment => (OffsetSegment(segment, distance), 0),
            Circle3d circle => (OffsetCircle(circle, distance, tolerance), 0),
            CircularArc3d arc => (OffsetArc(arc, distance, tolerance), 0),
            Ellipse3d ellipse => OffsetEllipse(ellipse, distance, tolerance),
            BSplineCurve spline => spline.CreateSimpleOffset(distance, tolerance),
            HomogeneousBSplineCurve spline when spline.TryToBSplineCurve(out var cartesian) =>
                cartesian.CreateSimpleOffset(distance, tolerance),
            _ => throw new NotSupportedException("Simple offsets require a line segment, circle, circular arc, ellipse, or Cartesian spline."),
        };
    }

    /// <summary>Creates an exact signed offset of a circular arc relative to a parallel reference normal.</summary>
    /// <param name="arc">The authored angular interval on a circle with positive radius.</param>
    /// <param name="referenceNormal">The finite reference normal, parallel or antiparallel to the circle plane normal within 0.0001 degrees.</param>
    /// <param name="distance">The finite distance, positive toward the tangent crossed with the reference normal.</param>
    /// <param name="tolerance">The positive finite radius tolerance. Radii in [−tolerance, tolerance) collapse to the center.</param>
    /// <returns>The exact offset arc or collapsed center, with zero sampled deviation.</returns>
    /// <remarks>A regular offset retains the original plane placement and angular interval. A collapsed center uses a degree-one spline on [0, 1].</remarks>
    /// <exception cref="ArgumentException">The arc or normal is invalid, or the distance or tolerance is invalid.</exception>
    /// <exception cref="InvalidOperationException">The resulting radius is below the negative tolerance.</exception>
    /// <exception cref="ArithmeticException">The resulting radius exceeds the finite range.</exception>
    /// <exception cref="NotSupportedException">The reference normal requires a noncircular offset.</exception>
    public static (ICurve3d Curve, double MaximumSampledDeviation) CreateSimple(
        CircularArc3d arc, Vector3d referenceNormal, double distance, double tolerance = .001)
    {
        ValidateOffset(distance, tolerance);
        if (!(arc.Circle.Radius > 0))
            throw new ArgumentException("A bounded circular arc with positive radius is required.", nameof(arc));
        if (!referenceNormal.TryGetLengthAndDirection(out var length, out var normal) ||
            !(length > Line3d.EffectiveZero && double.IsFinite(length)))
            throw new ArgumentException("A finite nonzero reference normal is required.", nameof(referenceNormal));

        var axis = arc.Circle.Frame.ZAxis;
        var alignment = normal.Dot(axis);
        var angle = Math.Atan2(normal.Cross(axis).Length, Math.Abs(alignment));
        if (!(angle < 1e-4 * (Math.PI / 180)))
            throw new NotSupportedException("The exact circular arc offset requires a parallel reference normal.");
        return (OffsetArc(arc, alignment >= 0 ? distance : -distance, tolerance), 0);
    }

    private static void ValidateOffset(double distance, double tolerance)
    {
        if (!double.IsFinite(distance))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
    }

    private static ICurve3d OffsetArc(CircularArc3d arc, double distance, double tolerance)
    {
        if (!(arc.Circle.Radius > 0))
            throw new ArgumentException("A bounded circular arc with positive radius is required.", nameof(arc));
        var offset = OffsetCircle(arc.Circle, distance, tolerance);
        return offset is Circle3d circle ? new CircularArc3d(circle, arc.StartAngleRadians, arc.EndAngleRadians) : offset;
    }

    private static LineSegment3d OffsetSegment(LineSegment3d segment, double distance)
    {
        if (!segment.Start.IsFinite || !segment.End.IsFinite ||
            !segment.End.OffsetFrom(segment.Start).TryNormalizeDirection(out var direction))
            throw new ArgumentException("The segment must have finite endpoints and a nonzero direction.", nameof(segment));

        var normal = new Vector3d(0, 0, 1);
        var right = direction.Cross(normal);
        if (right.Length < Line3d.EffectiveZero)
            right = direction.Cross(new(0, 1, 0));
        if (!right.TryNormalizeDirection(out var unit))
            throw new ArithmeticException("The offset direction cannot be represented.");
        var start = segment.Start.Along(unit, distance);
        var end = segment.End.Along(unit, distance);
        if (!start.IsFinite || !end.IsFinite || start == end)
            throw new ArithmeticException("The offset segment cannot be represented.");
        return new(start, end);
    }

    private static ICurve3d OffsetCircle(Circle3d circle, double distance, double tolerance)
    {
        var radius = circle.Radius + distance;
        if (!double.IsFinite(radius))
            throw new ArithmeticException("The offset radius exceeds the finite range.");
        if (radius < -tolerance)
            throw new InvalidOperationException("The offset circle would have a negative radius.");
        if (radius < tolerance)
            return new BSplineCurve(1, [circle.Center, circle.Center], [0, 0, 1, 1]);
        return new Circle3d(circle.Frame, radius);
    }

    private static (BSplineCurve Curve, double MaximumSampledDeviation) OffsetEllipse(
        Ellipse3d ellipse, double distance, double tolerance)
    {
        if (!(ellipse.XRadius > 0 && ellipse.YRadius > 0))
            throw new ArgumentException("The ellipse must have positive radii.", nameof(ellipse));
        return ellipse.ToBSplineCurve().CreateSimpleOffset(ellipse.Frame.ZAxis, distance, tolerance);
    }
}
