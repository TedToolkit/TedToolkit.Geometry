// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/teeth/bound.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

/// <summary>Planar derivative enclosures and an upper bound on the second derivative's length.</summary>
internal readonly record struct ToothDerivativeBounds(RoundedVector3d First, RoundedVector3d Second, double MaximumAcceleration)
{
    internal static RoundedVector3d UnboundedVector => new(Interval.Whole, Interval.Whole, default);
    internal static ToothDerivativeBounds Unknown => new(UnboundedVector, UnboundedVector, double.PositiveInfinity);
}

/// <summary>Outward enclosures used to certify tooth curves and their polygonal approximations.</summary>
internal static class ToothCurveBounds
{
    private const double MaximumPreciseAngle = 1_048_576;
    private const int AtanTermsAfterFirst = 13;
    private const double AtanRemainder = 1.5e-19;
    private static readonly Interval UnitRange = new(-1, 1);

    internal static Interval Pi => new(Math.PI, Math.BitIncrement(Math.PI));

    internal static Interval Exact(double value) => double.IsFinite(value) ? value : Interval.Whole;

    internal static Interval Negate(Interval value) => new(-value.High, -value.Low);

    internal static Interval Square(Interval value)
    {
        if (!IsFinite(value))
            return Interval.Whole;
        var square = value.Square();
        return new(Math.Max(0, square.Low), square.High);
    }

    internal static (Interval Sin, Interval Cos) GetSinCos(double angle)
    {
        if (!(Math.Abs(angle) <= MaximumPreciseAngle) || !CertifiedCurveSegments.TrySinCos(angle, out var values))
            return (UnitRange, UnitRange);
        return (ClampToUnitRange(values.Sin), ClampToUnitRange(values.Cos));
    }

    internal static Interval GetAtan(double value)
    {
        if (double.IsNaN(value))
            return Interval.Whole;
        var halfPi = Pi * 0.5;
        if (double.IsInfinity(value))
            return value > 0 ? halfPi : Negate(halfPi);

        Interval one = 1;
        var reciprocal = Math.Abs(value) > 1;
        var reduced = reciprocal ? one / Exact(value) : Exact(value);
        // Two halvings put the alternating series inside its 1/4 remainder bound.
        var u = Halve(Halve(reduced));
        if (!(u.Magnitude <= 0.25))
            return Interval.Whole;
        var square = Square(u);
        var series = one / (2 * AtanTermsAfterFirst + 1);
        for (var term = AtanTermsAfterFirst - 1; term >= 0; term--)
            series = one / (2 * term + 1) - square * series;
        var inner = 4 * (u * series + new Interval(-AtanRemainder, AtanRemainder));
        return reciprocal ? (value > 0 ? halfPi : Negate(halfPi)) - inner : inner;

        static Interval Halve(Interval argument) => argument / (1 + Sqrt(1 + Square(argument)));
    }

    internal static Interval GetAtan(Interval value)
    {
        if (!(value.Low <= value.High))
            return Interval.Whole;
        return new(GetAtan(value.Low).Low, GetAtan(value.High).High);
    }

    internal static (double Middle, double Radius) GetHalfWidth(double lower, double upper)
    {
        var middle = 0.5 * (lower + upper);
        var radius = Math.Max(middle - lower, upper - middle);
        return (middle, double.IsNaN(radius) ? double.PositiveInfinity : Math.BitIncrement(radius));
    }

    internal static (Interval Sin, Interval Cos) GetSinCos(Interval angle)
    {
        if (!IsFinite(angle))
            return (UnitRange, UnitRange);
        var (middle, radius) = GetHalfWidth(angle.Low, angle.High);
        if (!double.IsFinite(radius))
            return (UnitRange, UnitRange);
        var (sine, cosine) = GetSinCos(middle);
        var spread = new Interval(-radius, radius);
        // Both second derivatives are bounded in magnitude by one.
        var remainder = QuadraticFactor(radius, 0.5).High;
        var tail = new Interval(-remainder, remainder);
        return (ClampToUnitRange(sine + cosine * spread + tail), ClampToUnitRange(cosine + sine * spread + tail));
    }

    internal static RoundedVector3d Rotate(Interval angle, RoundedVector3d planarVector)
    {
        var (sine, cosine) = GetSinCos(angle);
        return new(cosine * planarVector.X - sine * planarVector.Y,
            sine * planarVector.X + cosine * planarVector.Y, default);
    }

    internal static double GetMaximumMagnitude(RoundedVector3d planarBox)
    {
        var square = Square(Exact(planarBox.X.Magnitude)) + Square(Exact(planarBox.Y.Magnitude));
        return Sqrt(square).High;
    }

    internal static double GetDistanceUpperBound(Point2d point, RoundedVector3d planarBox) =>
        GetMaximumMagnitude(new(Exact(point.X) - planarBox.X, Exact(point.Y) - planarBox.Y, default));

    internal static double GetDistanceUpperBound(Point2d first, Point2d second) =>
        GetDistanceUpperBound(first, new RoundedVector3d(Exact(second.X), Exact(second.Y), default));

    internal static Interval GetTaylorAround(Interval value, Interval slope, Interval curvature, double halfWidth) =>
        GetTaylor(value, slope, curvature, halfWidth, new(-halfWidth, halfWidth));

    internal static Interval GetTaylorFromEnd(Interval value, Interval slope, Interval curvature, double width, bool forward) =>
        GetTaylor(value, slope, curvature, width, forward ? new(0, width) : new(-width, 0));

    /// <summary>Bounds both directions of the Hausdorff error between the curve and its computed chord.</summary>
    internal static double GetChordError(double width, Point2d start, Point2d end, double endpointError,
        ToothDerivativeBounds derivatives)
    {
        if (!start.IsFinite || !end.IsFinite || !double.IsFinite(width) || !(endpointError >= 0 && double.IsFinite(endpointError)))
            return double.PositiveInfinity;
        var factor = QuadraticFactor(width, 0.125);
        var plain = derivatives.MaximumAcceleration >= 0 && double.IsFinite(derivatives.MaximumAcceleration)
            ? (factor * derivatives.MaximumAcceleration).High : double.PositiveInfinity;
        var across = GetAcrossChordError(factor, start, end, endpointError, derivatives);
        return (Exact(Math.Min(plain, across)) + Exact(endpointError)).High;
    }

    private static double GetAcrossChordError(Interval factor, Point2d start, Point2d end, double endpointError,
        ToothDerivativeBounds derivatives)
    {
        var slackSize = 2 * endpointError;
        var slack = new Interval(-slackSize, slackSize);
        var chordX = Exact(end.X) - Exact(start.X) + slack;
        var chordY = Exact(end.Y) - Exact(start.Y) + slack;
        var length = Sqrt(Square(chordX) + Square(chordY));
        if (!(length.Low > 0))
            return double.PositiveInfinity;

        // A fixed sign of the projection makes the curve a graph over the chord.
        var along = chordX * derivatives.First.X + chordY * derivatives.First.Y;
        if (!(along.Low > 0 || along.High < 0))
            return double.PositiveInfinity;
        var across = (chordX * derivatives.Second.Y - chordY * derivatives.Second.X) / length;
        return (factor * Exact(across.Magnitude)).High;
    }

    private static Interval GetTaylor(Interval value, Interval slope, Interval curvature, double width, Interval step) =>
        width >= 0 && double.IsFinite(width) ? value + slope * step + curvature * new Interval(0, QuadraticFactor(width, 0.5).High)
            : Interval.Whole;

    private static Interval QuadraticFactor(double width, double scale) => Exact(width) * Exact(width) * scale;

    internal static Interval Sqrt(Interval value) => value.High >= 0 && !double.IsNaN(value.Low)
        ? Interval.Outward(Math.Sqrt(Math.Max(0, value.Low)), Math.Sqrt(value.High)) : Interval.Whole;

    private static Interval ClampToUnitRange(Interval value) => new(Math.Max(-1, value.Low), Math.Min(1, value.High));

    private static bool IsFinite(Interval value) => double.IsFinite(value.Low) && double.IsFinite(value.High) && value.Low <= value.High;
}
