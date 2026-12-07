// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's surface/procedural_blend/chamfer.rs.

namespace TedToolkit.Geometry;

/// <summary>Specifies the requested dimensions of a chamfer before the supports supply its reference wedge.</summary>
public abstract record ChamferSize
{
    private ChamferSize() { }

    /// <summary>Specifies the setbacks measured along the first and second support, respectively.</summary>
    /// <param name="first">The setback on the named first face in model units.</param>
    /// <param name="second">The setback on the other face in model units.</param>
    /// <exception cref="ArgumentOutOfRangeException">A distance is nonpositive or nonfinite.</exception>
    public static ChamferSize FromSetbacks(double first, double second)
    {
        CheckDistance(first, nameof(first));
        CheckDistance(second, nameof(second));
        return new Distances(first, second);
    }

    /// <summary>Specifies a setback along the first support and the angle between that support and the chord.</summary>
    /// <param name="distance">The first setback in model units.</param>
    /// <param name="angleRadians">The chord's angle to the first face, between zero and π.</param>
    /// <exception cref="ArgumentOutOfRangeException">The distance or angle is outside its valid range.</exception>
    public static ChamferSize FromDistanceAndAngle(double distance, double angleRadians)
    {
        CheckDistance(distance, nameof(distance));
        if (!(angleRadians > 0 && angleRadians < Math.PI))
            throw new ArgumentOutOfRangeException(nameof(angleRadians));
        return new DistanceAngle(distance, angleRadians);
    }

    /// <summary>Specifies the chord length between the rails when the setbacks on the two faces are equal.</summary>
    /// <param name="length">The chord length in model units.</param>
    /// <exception cref="ArgumentOutOfRangeException">The length is nonpositive or nonfinite.</exception>
    public static ChamferSize FromChord(double length)
    {
        CheckDistance(length, nameof(length));
        return new Chord(length);
    }

    internal abstract ExactChamfer MeasureAt(double wedge);

    internal virtual double? KnifeOffset => null;

    private static void CheckDistance(double value, string parameter)
    {
        if (!(value > 0 && double.IsFinite(value)))
            throw new ArgumentOutOfRangeException(parameter);
    }

    private sealed record Distances(double First, double Second) : ChamferSize
    {
        internal override ExactChamfer MeasureAt(double wedge) => new SetbackChamfer(First, Second, wedge);
        internal override double? KnifeOffset => First == Second ? First : null;
    }

    private sealed record DistanceAngle(double Distance, double Angle) : ChamferSize
    {
        internal override ExactChamfer MeasureAt(double wedge) => new AngledChamfer(Distance, Angle, wedge);
    }

    private sealed record Chord(double Length) : ChamferSize
    {
        internal override ExactChamfer MeasureAt(double wedge) => new ChordChamfer(Length, wedge);
    }
}
