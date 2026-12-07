// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the rack-cut and hub flank geometry in solidcore/src/teeth/involute.rs.

using System.Collections.Immutable;
using Interval = TedToolkit.Geometry.RoundedInterval;
using static TedToolkit.Geometry.ToothCurveBounds;

namespace TedToolkit.Geometry;

/// <summary>Mathematics for the involute profile of a splined shaft or hub.</summary>
public static class InvoluteGeometry
{
    /// <summary>Evaluates the involute function, the tangent of the angle minus the angle in radians.</summary>
    public static double EvaluateFunction(double angleRadians) => Math.Tan(angleRadians) - angleRadians;
}

internal readonly record struct RackInvoluteFlank(double PitchRadius, double PitchThickness, double PressureSine, double PressureCosine)
{
    internal Point2d Evaluate(double height)
    {
        var angle = (PitchThickness / 2 - height / (PressureSine * PressureCosine)) / PitchRadius;
        var (sine, cosine) = Math.SinCos(angle);
        var axial = height * PressureCosine / PressureSine;
        return new((PitchRadius + height) * cosine - axial * sine, (PitchRadius + height) * sine + axial * cosine);
    }

    internal ToothDerivativeBounds GetDerivativeBounds(double lower, double upper)
    {
        var radius = Exact(PitchRadius);
        var sine = Exact(PressureSine);
        var cosine = Exact(PressureCosine);
        Interval height = new(lower, upper);
        var sc = sine * cosine;
        var rate = 1 / (radius * sc);
        var cotangent = cosine / sine;
        var angle = (Exact(PitchThickness) * .5 - height / sc) / radius;
        var radial = radius + height;
        var first = new RoundedVector3d(1 + rate * height * cotangent, cotangent - rate * radial, default);
        var second = new RoundedVector3d(2 * rate * cotangent - Square(rate) * radial,
            Negate(2 * rate) - Square(rate) * height * cotangent, default);
        return new(Rotate(angle, first), Rotate(angle, second), GetMaximumMagnitude(second));
    }

    internal double GetEvaluationError(double height, Point2d evaluated)
    {
        var radius = Exact(PitchRadius);
        var sine = Exact(PressureSine);
        var cosine = Exact(PressureCosine);
        var parameter = Exact(height);
        var angle = (Exact(PitchThickness) * .5 - parameter / (sine * cosine)) / radius;
        return GetDistanceUpperBound(evaluated, Rotate(angle, new(radius + parameter, parameter * cosine / sine, default)));
    }
}

/// <summary>The upper involute flank of one space in a splined hub.</summary>
public readonly record struct InvoluteHubFlank2d
{
    internal InvoluteHubFlank2d(double baseRadius, double baseHalfAngle, double from, double to)
    {
        BaseRadius = baseRadius;
        BaseHalfAngle = baseHalfAngle;
        Domain = new(from, to);
    }

    /// <summary>The hub involute's base circle radius in millimetres.</summary>
    public double BaseRadius { get; }

    /// <summary>The half-angle in radians of the tooth space at the base circle.</summary>
    public double BaseHalfAngle { get; }

    /// <summary>The allowed lengths unwound from the base circle, in millimetres.</summary>
    public ParameterInterval Domain { get; }

    /// <summary>Evaluates the flank at a length unwound from the base circle.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The unwound length lies outside the flank's domain.</exception>
    public Point2d Evaluate(double unwoundLength)
    {
        if (!(Domain.Min <= unwoundLength && unwoundLength <= Domain.Max))
            throw new ArgumentOutOfRangeException(nameof(unwoundLength));
        return EvaluateUnrestricted(unwoundLength);
    }

    private Point2d EvaluateUnrestricted(double unwoundLength)
    {
        var ratio = unwoundLength / BaseRadius;
        var angle = BaseHalfAngle - (ratio - Math.Atan(ratio));
        var radius = double.Hypot(BaseRadius, unwoundLength);
        var (sine, cosine) = Math.SinCos(angle);
        return new(radius * cosine, radius * sine);
    }

    /// <summary>Samples the flank, including both endpoints, with proved two-way chord error.</summary>
    /// <param name="tolerance">The maximum permitted chord deviation in millimetres.</param>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is outside the supported range.</exception>
    /// <exception cref="ToothOutlineException">The flank is uninitialized or the approximation cannot be proved.</exception>
    public ImmutableArray<Point2d> SamplePoints(double tolerance)
    {
        ToothOutline.ValidateTolerance(tolerance);
        if (!(Domain.Min < Domain.Max))
            throw new ToothOutlineException(ToothOutlineRefusal.NonfiniteGeometry);
        return ToothCurveSampling.Sample(EvaluateUnrestricted, GetEvaluationError, GetDerivativeBounds, Domain.Min, Domain.Max, tolerance);
    }

    internal ToothDerivativeBounds GetDerivativeBounds(double lower, double upper)
    {
        var baseRadius = Exact(BaseRadius);
        var length = new Interval(lower, upper);
        var baseSquared = Square(baseRadius);
        var lengthSquared = Square(length);
        var radiusSquared = baseSquared + lengthSquared;
        var radius = Sqrt(radiusSquared);
        var radiusFirst = length / radius;
        var radiusSecond = baseSquared / (radiusSquared * radius);
        var angleFirst = Negate(lengthSquared / (baseRadius * radiusSquared));
        var angleSecond = Negate(2 * length * baseRadius / Square(radiusSquared));
        var angle = GetAngle(length / baseRadius);
        var first = new RoundedVector3d(radiusFirst, radius * angleFirst, default);
        var second = new RoundedVector3d(radiusSecond - radius * Square(angleFirst),
            2 * radiusFirst * angleFirst + radius * angleSecond, default);
        return new(Rotate(angle, first), Rotate(angle, second), GetMaximumMagnitude(second));
    }

    internal double GetEvaluationError(double unwoundLength, Point2d evaluated)
    {
        var baseRadius = Exact(BaseRadius);
        var length = Exact(unwoundLength);
        var angle = GetAngle(length / baseRadius);
        var radius = Sqrt(Square(baseRadius) + Square(length));
        return GetDistanceUpperBound(evaluated, Rotate(angle, new(radius, default, default)));
    }

    private Interval GetAngle(Interval ratio) => Exact(BaseHalfAngle) - ratio + GetAtan(ratio);
}
