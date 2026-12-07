// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's primitive/api_curve_ops.rs offset dispatch and analytic overrides. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>Constructs signed offsets of spatial curves.</summary>
public static class CurveOffsets
{
    /// <summary>Creates a single signed offset using a reference normal inferred from the input curve.</summary>
    /// <param name="curve">A bounded line segment, circle, ellipse, or Cartesian B-spline.</param>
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
        if (!double.IsFinite(distance))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        return curve switch
        {
            LineSegment3d segment => (OffsetSegment(segment, distance), 0),
            Circle3d circle => (OffsetCircle(circle, distance, tolerance), 0),
            Ellipse3d ellipse => OffsetEllipse(ellipse, distance, tolerance),
            BSplineCurve spline => spline.CreateSimpleOffset(distance, tolerance),
            HomogeneousBSplineCurve spline when spline.TryToBSplineCurve(out var cartesian) =>
                cartesian.CreateSimpleOffset(distance, tolerance),
            _ => throw new NotSupportedException("Simple offsets require a line segment, circle, ellipse, or Cartesian spline."),
        };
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
