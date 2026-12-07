// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from the parameter mapping and clipping routines in SmExtent2d.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public readonly partial record struct Bounds2d
{
    private const double InversionZero = 1e-6;
    private const double LineBoundaryTolerance = EffectiveZero * 100;
    private const double ClipTolerance = InversionZero / 10000;
    private const double UnclippableParameter = 1e20;

    /// <summary>Checks each axis for periodic containment and returns the two representatives.</summary>
    /// <remarks>A period of zero selects nonperiodic containment on that axis.</remarks>
    public bool ContainsPeriodic(Point2d point, double uPeriod, double vPeriod, out Point2d representative, double tolerance = 0)
    {
        var containsU = U.ContainsPeriodic(point.X, uPeriod, out var u, tolerance);
        var containsV = V.ContainsPeriodic(point.Y, vPeriod, out var v, tolerance);
        representative = new(u.Value, v.Value);
        return containsU && containsV;
    }

    /// <summary>Whether at least one pair of axes has disjoint periodic intervals.</summary>
    public bool IsDisjointPeriodicFrom(Bounds2d other, double uPeriod, double vPeriod) =>
        U.IsDisjointPeriodicFrom(other.U, uPeriod) || V.IsDisjointPeriodicFrom(other.V, vPeriod);

    /// <summary>Returns the Cartesian product of the per-axis periodic intersections, in first-axis order.</summary>
    /// <remarks>A nonperiodic disjoint axis can contribute an initial interval, preserving the native result encoding.</remarks>
    public IReadOnlyList<Bounds2d> IntersectPeriodic(
        Bounds2d other, double uPeriod, double vPeriod, bool splitAtBoundaries = false)
    {
        U.TryIntersectPeriodic(other.U, uPeriod, out var uIntersections, splitAtBoundaries);
        V.TryIntersectPeriodic(other.V, vPeriod, out var vIntersections, splitAtBoundaries);
        var result = new Bounds2d[uIntersections.Count * vIntersections.Count];
        var index = 0;
        foreach (var u in uIntersections)
        foreach (var v in vIntersections)
            result[index++] = new(u, v);
        return result;
    }

    /// <summary>Evaluates the normalized coordinates and clamps the resulting point to the encoded bounds.</summary>
    public Point2d Evaluate(double u, double v) => Clamp(new(_u.Evaluate(u), _v.Evaluate(v)));

    /// <summary>Evaluates a normalized coordinate along the first axis and clamps it to the two endpoints.</summary>
    public double EvaluateU(double parameter) => U.Clamp(_u.Evaluate(parameter));

    /// <summary>Evaluates a normalized coordinate along the second axis and clamps it to the two endpoints.</summary>
    public double EvaluateV(double parameter) => V.Clamp(_v.Evaluate(parameter));

    /// <summary>Inverts the normalized mapping for a contained point, clamping boundary hits to the domain.</summary>
    /// <remarks>A coordinate on an axis whose length is at most 1e-6 can invert to one, following SMLib.</remarks>
    public bool TryInvert(Point2d point, out Point2d parameters, double tolerance = EffectiveZero)
    {
        if (IsOnBoundary(point, tolerance))
            point = Clamp(point);
        if (!Contains(point, tolerance))
        {
            parameters = default;
            return false;
        }

        var u = InvertAxis(point.X, _u);
        var v = InvertAxis(point.Y, _v);
        var valid = u != -1 && v != -1;
        parameters = valid ? new(Math.Clamp(u, 0, 1), Math.Clamp(v, 0, 1)) : new(u, v);
        return valid;
    }

    /// <summary>Clamps each coordinate using the encoded corners, with the maximum taking precedence.</summary>
    public Point2d Clamp(Point2d point) => new(_u.ClampEncoded(point.X), _v.ClampEncoded(point.Y));

    /// <summary>
    /// Clips the line from its origin to the supplied signed parameter. A nearly parallel
    /// line that cannot reach a required edge returns SMLib's failure encoding, 1e20.
    /// </summary>
    public double ClipLine(Point2d origin, Vector2d direction, double endParameter)
    {
        var sign = endParameter < 0 ? -1 : 1;
        if (StartsOutward(_u, origin.X, direction.X * sign) || StartsOutward(_v, origin.Y, direction.Y * sign))
            return 0;

        var end = origin.Along(direction, endParameter);
        var clipped = endParameter;
        if (Contains(end, ClipTolerance))
            return clipped;

        if (!TryClipAxis(_u, origin.X, end.X, ref clipped))
            return UnclippableParameter;
        end = origin.Along(direction, clipped);
        return TryClipAxis(_v, origin.Y, end.Y, ref clipped) ? clipped : UnclippableParameter;
    }

    /// <summary>
    /// Finds the parameter interval of an infinite line through the extent. Each crossing
    /// uses the exact edge coordinate and checks the other coordinate within its tolerance.
    /// </summary>
    public bool TryIntersectLine(Point2d origin, Vector2d direction, out ParameterInterval parameters,
        double uTolerance = LineBoundaryTolerance, double? vTolerance = null)
    {
        var toleranceV = vTolerance ?? uTolerance;
        var intersections = ParameterInterval.Empty;
        AddAxisCrossings(_u, _v, origin.X, origin.Y, direction.X, direction.Y, toleranceV, ref intersections);
        AddAxisCrossings(_v, _u, origin.Y, origin.X, direction.Y, direction.X, uTolerance, ref intersections);
        var found = intersections.Max > intersections.Min - Math.Max(uTolerance, toleranceV);
        parameters = found ? intersections : ParameterInterval.Empty;
        return found;
    }

    /// <summary>Whether one-sided evaluation should select the first coordinate's minimum side.</summary>
    public bool IsOnUMinimumSide(double u) => !(u > _u.Midpoint);

    /// <summary>Whether one-sided evaluation should select the second coordinate's minimum side.</summary>
    public bool IsOnVMinimumSide(double v) => !(v > _v.Midpoint);

    /// <summary>Maps a point to another parameter domain, optionally swapping the normalized coordinates.</summary>
    public bool TryMapTo(Point2d point, Bounds2d target, out Point2d mapped, bool transpose = false)
    {
        if (!TryInvert(point, out var parameters))
        {
            mapped = default;
            return false;
        }

        mapped = transpose ? target.Evaluate(parameters.Y, parameters.X) : target.Evaluate(parameters.X, parameters.Y);
        return true;
    }

    /// <summary>Replaces unbounded edges with finite sampling bounds in the XY plane at Z = 0.</summary>
    public Bounds3d ApproximateUnbounded(Point2d? center = null, double halfSize = 33) =>
        ApproximateUnbounded(out _, center, halfSize);

    /// <summary>Also returns the expanded sampling rectangle with padding at the originally unbounded edges.</summary>
    public Bounds3d ApproximateUnbounded(out Bounds2d expanded, Point2d? center = null, double halfSize = 33)
    {
        var u = _u.ApproximateUnboundedAxis(center?.X, halfSize, out var expandedU);
        var v = _v.ApproximateUnboundedAxis(center?.Y, halfSize, out var expandedV);
        Empty.TryWithBounds(new(expandedU.Min, expandedV.Min), new(expandedU.Max, expandedV.Max), out expanded);
        return new(new Point3d(u.Min, v.Min, 0), new Point3d(u.Max, v.Max, 0));
    }

    private static double InvertAxis(double value, ParameterInterval interval)
    {
        var numerator = value - interval.Min;
        var denominator = interval.Length;
        return Math.Abs(denominator) > InversionZero ? numerator / denominator
            : Math.Abs(numerator) <= InversionZero ? 1
            : -1;
    }

    private static bool StartsOutward(ParameterInterval axis, double origin, double direction) =>
        (ParameterInterval.Same(axis.Min, origin) && direction < -LineBoundaryTolerance) ||
        (ParameterInterval.Same(axis.Max, origin) && direction > LineBoundaryTolerance);

    private static bool TryClipAxis(ParameterInterval axis, double origin, double target, ref double parameter)
    {
        double boundary;
        if (target < axis.Min - ClipTolerance)
            boundary = axis.Min;
        else if (target > axis.Max + ClipTolerance)
            boundary = axis.Max;
        else
            return true;

        var traveled = target - origin;
        var required = boundary - origin;
        if (Math.Abs(traveled) < EffectiveZero * Math.Abs(required))
            return false;
        parameter = parameter * required / traveled;
        return true;
    }

    private static void AddAxisCrossings(ParameterInterval axis, ParameterInterval transverse, double origin, double otherOrigin,
        double direction, double otherDirection, double tolerance, ref ParameterInterval intersections)
    {
        if (!(Math.Abs(direction) > EffectiveZero))
            return;

        var minParameter = (axis.Min - origin) / direction;
        var maxParameter = (axis.Max - origin) / direction;
        if (transverse.Contains(otherOrigin + minParameter * otherDirection, tolerance))
            intersections = intersections.Include(minParameter);
        if (transverse.Contains(otherOrigin + maxParameter * otherDirection, tolerance))
            intersections = intersections.Include(maxParameter);
    }
}
