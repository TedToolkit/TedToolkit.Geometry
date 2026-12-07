// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the spatial case of SmCurve::ApproximateLength in USD BRep v1.0.2.
// Adapts the planar case from SolidCore's curve/curve/p2.rs.

namespace TedToolkit.Geometry;

/// <summary>Measures the lengths of spatial and planar curves.</summary>
public static partial class CurveLength
{
    /// <summary>Estimates length by summing consecutive chords through uniformly spaced parameter samples.</summary>
    /// <param name="curve">The evaluated spatial curve.</param>
    /// <param name="segmentCount">The positive number of chords. One additional sample includes both endpoints.</param>
    /// <param name="interval">An interval of finite width within the curve domain. Null uses the entire domain.</param>
    /// <returns>The sampled polygon length, or zero for an interval containing a single parameter.</returns>
    /// <remarks>
    /// Every sampled interior joint uses the right-hand position, including an interval bound at that joint.
    /// A chord can bridge a position break. Each endpoint of the natural domain uses its in-domain position.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval or segment count is invalid.</exception>
    /// <exception cref="ArithmeticException">A sample or the accumulated length is undefined or exceeds the finite range.</exception>
    public static double ApproximateLength(this ICurve3d curve, int segmentCount = 5, ParameterInterval? interval = null)
    {
        ArgumentNullException.ThrowIfNull(curve);
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(segmentCount);
        var domain = interval ?? ParameterInterval.FromEndpoints(curve.DomainStart, curve.DomainEnd);
        if (!(curve.DomainStart <= domain.Min && domain.Min <= domain.Max && domain.Max <= curve.DomainEnd &&
              double.IsFinite(domain.Length)))
            throw new ArgumentOutOfRangeException(nameof(interval), "A finite interval within the curve domain is required.");

        return MeasureChords(domain, segmentCount, curve.Evaluate, SplineKnotSide.Right);
    }

    /// <summary>Estimates a planar curve's length and oriented tangent turn from uniform parameter samples.</summary>
    /// <param name="curve">The curve in the plane.</param>
    /// <param name="segmentCount">The positive number of chords. One additional sample includes both endpoints.</param>
    /// <param name="interval">A closed finite part of the curve. Null uses the entire domain.</param>
    /// <returns>The sampled polygon length and net turn in radians, positive counterclockwise.</returns>
    /// <remarks>The endpoint tangents fix the turn modulo a full revolution. The accumulated local turns determine
    /// the revolution count. Use enough segments to keep each sampled turn below π in magnitude.
    /// The right-hand derivative is used at an interior knot. A turn involving a negligible tangent contributes zero.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval or segment count is invalid.</exception>
    /// <exception cref="ArithmeticException">A sample or length is outside the finite range.</exception>
    public static (double Length, double TurnRadians) ApproximateLengthAndTurn(this ICurve2d curve, int segmentCount = 5,
        ParameterInterval? interval = null)
    {
        ArgumentNullException.ThrowIfNull(curve);
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(segmentCount);
        var domain = interval ?? ParameterInterval.FromEndpoints(curve.DomainStart, curve.DomainEnd);
        if (!(curve.DomainStart <= domain.Min && domain.Min <= domain.Max && domain.Max <= curve.DomainEnd &&
              double.IsFinite(domain.Length)))
            throw new ArgumentOutOfRangeException(nameof(interval), "A finite interval within the curve domain is required.");

        var first = ReadSample(domain.Min);
        if (domain.Length == 0)
            return default;
        var last = ReadSample(domain.Max);
        if (curve is Line2d)
            return (Distance(first.Point, last.Point), 0);

        var length = 0d;
        var sampledTurn = 0d;
        var previous = first;
        for (var i = 0; i < segmentCount; i++)
        {
            var current = i == segmentCount - 1 ? last : ReadSample(domain.Evaluate((i + 1) / (double)segmentCount));
            length += Distance(previous.Point, current.Point);
            sampledTurn += SignedTurn(previous.Direction, current.Direction);
            previous = current;
        }
        if (!double.IsFinite(length))
            throw new ArithmeticException("The sampled planar length exceeds the finite range.");

        var baseTurn = SignedTurn(first.Direction, last.Direction);
        var revolutions = Math.Round((sampledTurn - baseTurn) / Math.Tau, MidpointRounding.AwayFromZero);
        return (length, baseTurn + revolutions * Math.Tau);

        (Point2d Point, Vector3d Direction) ReadSample(double parameter)
        {
            var (point, derivative) = curve.EvaluateWithDerivative(parameter, SplineKnotSide.Right);
            if (!double.IsFinite(point.X) || !double.IsFinite(point.Y) ||
                !double.IsFinite(derivative.X) || !double.IsFinite(derivative.Y))
                throw new ArithmeticException("A planar curve sample is outside the finite range.");
            var tangent = new Vector3d(derivative.X, derivative.Y, 0);
            return (point, tangent.TryGetLengthAndDirection(out var speed, out var unit) && speed >= 1e-11 ? unit : default);
        }

        static double Distance(Point2d a, Point2d b)
        {
            var distance = new Vector3d(a.X - b.X, a.Y - b.Y, 0).Length;
            return double.IsFinite(distance) ? distance : throw new ArithmeticException("A planar chord exceeds the finite range.");
        }

        static double SignedTurn(Vector3d a, Vector3d b)
        {
            if (a == default || b == default)
                return 0;
            var cross = a.Cross(b).Z;
            var angle = Math.Atan2(Math.Abs(cross), a.Dot(b));
            return cross < 0 ? -angle : angle;
        }
    }

    internal static double MeasureChords(ParameterInterval interval, int segmentCount,
        Func<double, SplineKnotSide, Point3d> evaluate, SplineKnotSide endSide)
    {
        var previous = evaluate(interval.Min, SplineKnotSide.Right);
        if (!previous.IsFinite)
            throw new ArithmeticException("The chord sample is outside the finite coordinate range.");
        if (interval.Min == interval.Max)
            return 0;

        var length = 0d;
        for (var i = 0; i < segmentCount; i++)
        {
            var parameter = interval.Evaluate((i + 1) / (double)segmentCount);
            var point = evaluate(parameter, parameter == interval.Max ? endSide : SplineKnotSide.Right);
            length += point.OffsetFrom(previous).Length;
            previous = point;
        }
        if (!double.IsFinite(length))
            throw new ArithmeticException("A chord sample or the total length exceeds the finite coordinate range.");
        return length;
    }
}
