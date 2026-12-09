// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts curve/curve/bspline_part.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Reads B-spline forms of curves with a native spline part.</summary>
public static class CurveSplinePart
{
    /// <summary>Gets the B-spline form of a spline, line segment, or bounded analytic conic.</summary>
    /// <param name="curve">The curve in its authored position and traversal direction.</param>
    /// <returns>The spline itself, the analytic curve's bounded form, or null for other representations.</returns>
    /// <remarks>The analytic form keeps the spatial endpoints and orientation. A rational conic can use a different interior parameterization.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArithmeticException">The analytic form exceeds the representable range.</exception>
    public static BSplineCurve? GetSplinePart(this ICurve3d curve)
    {
        ArgumentNullException.ThrowIfNull(curve);
        return curve switch
        {
            BSplineCurve spline => spline,
            LineSegment3d segment => segment.ToBSplineCurve(),
            Circle3d circle => circle.ToBSplineCurve(),
            CircularArc3d arc => arc.ToBSplineCurve(),
            Ellipse3d ellipse => ellipse.ToBSplineCurve(),
            EllipticalArc3d arc => arc.ToBSplineCurve(),
            Hyperbola3d hyperbola => hyperbola.ToBSplineCurve(),
            Parabola3d parabola => parabola.ToBSplineCurve(),
            _ => null,
        };
    }

    /// <summary>Gets the exact B-spline form of an unbounded line on a supplied finite interval.</summary>
    /// <param name="line">The line with its authored origin and parameter speed.</param>
    /// <param name="interval">The increasing finite interval of the original line parameter.</param>
    /// <returns>A clamped degree-one spline in the original line parameter.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The interval is unbounded or lacks a finite positive width.</exception>
    /// <exception cref="ArgumentException">The line has an invalid origin or direction.</exception>
    /// <exception cref="ArithmeticException">A line endpoint exceeds the representable range.</exception>
    public static BSplineCurve GetSplinePart(this Line3d line, ParameterInterval interval)
    {
        if (!(interval.IsBounded && interval.Length > 0 && double.IsFinite(interval.Length)))
            throw new ArgumentOutOfRangeException(nameof(interval));
        if (!Line3d.TryCreate(line.Origin, line.Direction, out _))
            throw new ArgumentException("The line requires a finite origin and a regular direction.", nameof(line));
        var start = line.Evaluate(interval.Min);
        var end = line.Evaluate(interval.Max);
        if (!start.IsFinite || !end.IsFinite)
            throw new ArithmeticException("A line spline endpoint exceeds the finite range.");
        return new(1, [start, end], [interval.Min, interval.Min, interval.Max, interval.Max]);
    }

    /// <summary>Creates the finite B-spline carrier that SolidCore stores for an infinite line.</summary>
    /// <param name="line">The infinite line with its authored origin, direction and parameter speed.</param>
    /// <param name="carrier">The clamped degree-one spline, or null when the line has no representable carrier.</param>
    /// <returns>True when the line has finite data and the carrier has finite endpoints and a finite nonzero control-point displacement.</returns>
    /// <remarks>
    /// The carrier has numeric knots at −1234567 and 1234567 in the line's original parameter.
    /// Its ordinary evaluation domain is finite. Use the original line for queries on the unbounded support.
    /// </remarks>
    public static bool TryGetNativeSplineCarrier(this Line3d line, [NotNullWhen(true)] out BSplineCurve? carrier)
    {
        carrier = null;
        if (!line.Origin.IsFinite || !line.Direction.IsFinite || line.Direction == default)
            return false;

        var extent = ParameterInterval.Unbounded;
        var start = line.Evaluate(extent.Min);
        var end = line.Evaluate(extent.Max);
        if (!start.IsFinite || !end.IsFinite)
            return false;
        var displacement = end.OffsetFrom(start);
        if (!displacement.IsFinite || displacement == default)
            return false;

        carrier = new(1, [start, end], [extent.Min, extent.Min, extent.Max, extent.Max]);
        return true;
    }
}
