// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/teeth/pair.rs.

namespace TedToolkit.Geometry;

/// <summary>Which side of a tooth outline contains the part's material.</summary>
public enum ToothMaterialSide
{
    /// <summary>Material lies inside the outline, as on an external shaft.</summary>
    Inside,
    /// <summary>Material lies outside the outline, as on the opening of a hub.</summary>
    Outside,
}

/// <summary>A toothed outline and the position of its own axis.</summary>
/// <param name="Outline">The outline in the part's local coordinates.</param>
/// <param name="MaterialSide">The side of the outline occupied by material.</param>
/// <param name="Axis">The position of the axis in the common plane.</param>
public sealed record ToothPart(ToothOutline Outline, ToothMaterialSide MaterialSide, Point2d Axis);

/// <summary>The sampled clearance extrema across a rotational sweep.</summary>
/// <param name="Minimum">The smallest measured gap, or null when every sample was outside reach.</param>
/// <param name="MaximumDistance">The largest sampled minimum distance, or null when a sample was outside reach.</param>
/// <param name="AngleAtMinimum">The first angle that reaches the minimum, or the starting angle when no gap was measured.</param>
public readonly record struct ToothGapSweep(ToothGap? Minimum, double? MaximumDistance, double AngleAtMinimum);

/// <summary>Two toothed parts related by a fixed ratio of rotation.</summary>
/// <param name="First">The driving part.</param>
/// <param name="Second">The following part.</param>
/// <param name="RotationRatio">The second part's rotation in radians per radian of the first.</param>
/// <param name="SecondStartAngle">The angle of the second part when the first part is at zero, in radians.</param>
/// <param name="CycleAngle">The first part's angular period in radians.</param>
public sealed record ToothPair(ToothPart First, ToothPart Second, double RotationRatio, double SecondStartAngle, double CycleAngle)
{
    /// <summary>The largest supported number of angular samples per sweep.</summary>
    public const int MaximumSweepSteps = 100_000;

    /// <summary>The maximum total number of boundary samples across the angles of a sweep.</summary>
    public const long MaximumSweepSamples = 50_000_000;

    /// <summary>Gets the orientation and fixed axis of the following part at a driving angle in radians.</summary>
    public (double AngleRadians, Point2d Axis) GetSecondPlacement(double firstAngleRadians) =>
        (SecondStartAngle + RotationRatio * firstAngleRadians, Second.Axis);

    /// <summary>Gets both checked polygonal boundaries in their own local coordinates.</summary>
    public (ToothBody First, ToothBody Second) GetBodies() =>
        (ToothBody.FromOutline(First.Outline, First.MaterialSide), ToothBody.FromOutline(Second.Outline, Second.MaterialSide));

    /// <summary>Measures the signed clearance at a driving angle in radians, within the specified search reach.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The angle or search reach is outside the supported range.</exception>
    /// <exception cref="ToothMeasurementException">A placement is invalid or the chord comparison budget was exceeded.</exception>
    public ToothGap? MeasureGapAt(double firstAngleRadians, double reach)
    {
        var bodies = GetBodies();
        return MeasureGapAt(bodies.First, bodies.Second, firstAngleRadians, reach);
    }

    /// <summary>Measures clearance at equally spaced angles from the start of a sweep to its excluded end.</summary>
    /// <param name="startAngle">The included driving angle in radians.</param>
    /// <param name="endAngle">The excluded driving angle in radians.</param>
    /// <param name="steps">The number of sample angles.</param>
    /// <param name="reach">The positive search distance in model units.</param>
    /// <exception cref="ArgumentOutOfRangeException">The step count, a sampled angle, or the reach is outside the supported range.</exception>
    /// <exception cref="ToothMeasurementException">A placement is invalid or a measurement budget was exceeded.</exception>
    public ToothGapSweep MeasureSweep(double startAngle, double endAngle, int steps, double reach)
    {
        if (steps is < 1 or > MaximumSweepSteps)
            throw new ArgumentOutOfRangeException(nameof(steps));
        ToothBody.ValidateReach(reach);
        var (first, second) = GetBodies();
        var work = steps * ToothBody.CountSamples(first, second, reach);
        if (!(work <= MaximumSweepSamples))
            throw new ToothMeasurementException(ToothMeasurementRefusal.TooManySweepSamples);

        ToothGap? minimum = null;
        double? maximum = double.NegativeInfinity;
        var leastAt = startAngle;
        for (var i = 0; i < steps; i++)
        {
            var angle = startAngle + (endAngle - startAngle) * i / steps;
            if (MeasureGapAt(first, second, angle, reach) is { } gap)
            {
                if (minimum is not { } least || gap.Distance < least.Distance)
                {
                    minimum = gap;
                    leastAt = angle;
                }
                if (maximum is { } most)
                    maximum = Math.Max(most, gap.Distance);
            }
            else
                maximum = null;
        }
        return new(minimum, maximum, leastAt);
    }

    /// <summary>Measures one driving cycle starting at zero, using a full turn when the cycle angle is zero or nonfinite.</summary>
    public ToothGapSweep MeasureCycle(int steps, double reach) =>
        MeasureSweep(0, CycleAngle != 0 && double.IsFinite(CycleAngle) ? CycleAngle : Math.Tau, steps, reach);

    private ToothGap? MeasureGapAt(ToothBody first, ToothBody second, double firstAngleRadians, double reach)
    {
        if (!(firstAngleRadians > -1e6 && firstAngleRadians <= 1e6))
            throw new ArgumentOutOfRangeException(nameof(firstAngleRadians));
        if (!IsValidAxis(First.Axis))
            throw new ToothMeasurementException(ToothMeasurementRefusal.FirstAxis);
        var (angle, axis) = GetSecondPlacement(firstAngleRadians);
        if (!double.IsFinite(angle) || !IsValidAxis(axis))
            throw new ToothMeasurementException(ToothMeasurementRefusal.SecondPlacement);
        return first.Place(firstAngleRadians, First.Axis).MeasureGap(second.Place(angle, axis), reach);
    }

    private static bool IsValidAxis(Point2d axis) =>
        Math.Abs(axis.X) <= ToothOutline.MaximumLength && Math.Abs(axis.Y) <= ToothOutline.MaximumLength;
}
