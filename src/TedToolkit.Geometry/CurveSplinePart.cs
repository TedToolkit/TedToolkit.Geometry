// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts curve/curve/bspline_part.rs.

namespace TedToolkit.Geometry;

/// <summary>Reads the bounded B-spline form of a curve with a native spline part.</summary>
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
    /// <exception cref="ArgumentOutOfRangeException">The interval lacks a finite positive width.</exception>
    /// <exception cref="ArgumentException">The line has an invalid origin or direction.</exception>
    /// <exception cref="ArithmeticException">A line endpoint exceeds the representable range.</exception>
    public static BSplineCurve GetSplinePart(this Line3d line, ParameterInterval interval)
    {
        if (!(interval.Length > 0 && double.IsFinite(interval.Length)))
            throw new ArgumentOutOfRangeException(nameof(interval));
        if (!Line3d.TryCreate(line.Origin, line.Direction, out _))
            throw new ArgumentException("The line requires a finite origin and a regular direction.", nameof(line));
        var start = line.Evaluate(interval.Min);
        var end = line.Evaluate(interval.Max);
        if (!start.IsFinite || !end.IsFinite)
            throw new ArithmeticException("A line spline endpoint exceeds the finite range.");
        return new(1, [start, end], [interval.Min, interval.Min, interval.Max, interval.Max]);
    }
}
