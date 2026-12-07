// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmCompositeCurve::CalculateBoundingBox and its child control-polygon enclosures, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Spatial and tangent-direction enclosures of a composite interval.</summary>
/// <param name="AxisAligned">Bounds in world coordinates.</param>
/// <param name="Oriented">Bounds in the first included control polygon's basis.</param>
/// <param name="TangentDirections">A polar enclosure of the nonzero control-edge directions in traversal order.</param>
public readonly record struct CompositeCurveEnclosure(Bounds3d AxisAligned, PseudoBox3d Oriented, PolarBox3d TangentDirections);

internal delegate void CurveControlHullVisitor(ReadOnlySpan<Point3d> points);

public sealed partial class CompositeCurve3d
{
    /// <summary>Encloses the selected portion of a composite and its tangent directions.</summary>
    /// <param name="interval">A closed subinterval of the composite. Null uses the entire domain.</param>
    /// <returns>The three enclosures. An empty composite has empty enclosures.</returns>
    /// <remarks>
    /// Each included child is clipped in its source parameters. The control hulls enclose the resulting curve pieces.
    /// A point interval uses the usual one-sided position. Edges across positional jumps contribute no tangent directions.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The interval is outside the domain.</exception>
    /// <exception cref="NotSupportedException">A child has no supported control-hull representation.</exception>
    /// <exception cref="ArithmeticException">A child projection or a bound cannot be represented.</exception>
    public CompositeCurveEnclosure GetEnclosure(ParameterInterval? interval = null)
    {
        if (_segments.Length == 0)
            return default;
        var domain = ValidateSubinterval(interval);
        var accumulator = new CurveEnclosureAccumulator();
        if (domain.Length == 0)
            accumulator.Include([Evaluate(domain.Min)]);
        else
            VisitIncludedHulls(domain, reversed: false, accumulator.Include);
        return new(accumulator.AxisAligned, accumulator.Oriented, accumulator.TangentDirections);
    }

    private void VisitIncludedHulls(ParameterInterval interval, bool reversed, CurveControlHullVisitor visit)
    {
        for (var position = 0; position < _segments.Length; position++)
        {
            var index = reversed ? _segments.Length - 1 - position : position;
            if (!TryGetSlice(index, interval, out _, out var source))
                continue;
            var segment = _segments[index];
            if (source.Length == 0)
            {
                visit([segment.Curve.Evaluate(source.Min, SplineKnotSide.Left)]);
                visit([segment.Curve.Evaluate(source.Min, SplineKnotSide.Right)]);
            }
            else
                VisitSourceHulls(segment.Curve, source, segment.Reversed != reversed, visit);
        }
    }

    private static void VisitSourceHulls(ICurve3d curve, ParameterInterval interval, bool reversed, CurveControlHullVisitor visit)
    {
        switch (curve)
        {
            case CompositeCurve3d composite:
                composite.VisitIncludedHulls(interval, reversed, visit);
                return;
            case HomogeneousBSplineCurve homogeneous:
                homogeneous.VisitControlHulls(interval, reversed, visit);
                return;
        }

        if (ConvertExact(curve) is { } exact)
        {
            exact.VisitControlHulls(interval, reversed, visit);
            return;
        }

        // Clip an analytic trace before converting it when the rational span uses different parameters.
        var geometry = curve switch
        {
            Circle3d circle => new CircularArc3d(circle, interval.Min, interval.Max).ToBSplineCurve(),
            CircularArc3d arc => new CircularArc3d(arc.Circle, interval.Min, interval.Max).ToBSplineCurve(),
            Ellipse3d ellipse => new EllipticalArc3d(ellipse, interval.Min, interval.Length).ToBSplineCurve(),
            EllipticalArc3d arc => new EllipticalArc3d(arc.Ellipse, arc.StartAngleRadians + arc.SweepRadians * interval.Min,
                arc.SweepRadians * interval.Length).ToBSplineCurve(),
            Hyperbola3d hyperbola => hyperbola.WithDomain(interval).ToBSplineCurve(),
            _ => throw new NotSupportedException($"A control enclosure is unavailable for {curve.GetType().Name}."),
        };
        geometry.VisitControlHulls(new(geometry.DomainStart, geometry.DomainEnd), reversed, visit);
    }
}
