// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the tangent-constrained circles in SmGeomUtility.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public readonly partial record struct CircularArc3d
{
    /// <summary>Constructs an oriented circular arc through two points with a prescribed start tangent.</summary>
    /// <param name="start">The first point on the circle.</param>
    /// <param name="startTangent">A direction pointing forward along the arc at the start.</param>
    /// <param name="end">The last point on the circle.</param>
    /// <param name="arc">The circular arc on success.</param>
    /// <param name="middleControl">
    /// The homogeneous middle control of the rational quadratic, together with its weight.
    /// Endpoint weights are one. A semicircle has a zero middle weight and a finite weighted position.
    /// </param>
    /// <returns>False for degenerate or non-finite data, or when the result is unrepresentable.</returns>
    public static bool TryCreateFromStartTangent(Point3d start, Vector3d startTangent, Point3d end,
        out CircularArc3d arc, out (Vector3d WeightedPosition, double Weight) middleControl)
    {
        arc = default;
        middleControl = default;
        if (!startTangent.TryNormalizeDirection(out var tangent) ||
            !TryCreateTangentArc(start, tangent, end, out var result, out var halfChord, out var weight))
            return false;

        var weightedPosition = start.OffsetFrom(default).Scale(weight).Add(tangent.Scale(halfChord));
        if (!weightedPosition.IsFinite)
            return false;

        arc = result;
        middleControl = (weightedPosition, weight);
        return true;
    }

    /// <summary>Constructs a circle through two points and verifies its tangent direction at each end.</summary>
    /// <param name="start">The first point on the circle.</param>
    /// <param name="startTangent">A direction pointing forward along the arc at the start.</param>
    /// <param name="end">The last point on the circle.</param>
    /// <param name="endTangent">The tangent line direction at the end. Either orientation is accepted.</param>
    /// <param name="angleToleranceRadians">Maximum angle between the computed and supplied end tangent lines, in radians.</param>
    /// <param name="arc">The circular arc on success.</param>
    /// <returns>False for parallel input tangents, an end tangent outside tolerance, or a degenerate circle.</returns>
    public static bool TryCreateFromTangents(Point3d start, Vector3d startTangent, Point3d end, Vector3d endTangent,
        double angleToleranceRadians, out CircularArc3d arc)
    {
        arc = default;
        if (!double.IsFinite(angleToleranceRadians) || angleToleranceRadians < 0 ||
            !startTangent.TryNormalizeDirection(out var first) || !endTangent.TryNormalizeDirection(out var second) ||
            first.Cross(second).Length < Line3d.EffectiveZero ||
            !TryCreateTangentArc(start, first, end, out var result, out _, out _))
            return false;

        var frame = result.Circle.Frame;
        var (sin, cos) = Math.SinCos(result.EndAngleRadians);
        var tangent = frame.XAxis.Scale(-sin).Add(frame.YAxis.Scale(cos));
        if (!IsWithinTangentTolerance(tangent, second, angleToleranceRadians))
            return false;

        arc = result;
        return true;
    }

    private static bool TryCreateTangentArc(Point3d start, Vector3d tangent, Point3d end,
        out CircularArc3d arc, out double halfChord, out double halfSweepCosine)
    {
        arc = default;
        halfChord = 0;
        halfSweepCosine = 0;
        var chord = end.OffsetFrom(start);
        var length = chord.Length;
        if (!(length > 0) || !double.IsFinite(length))
            return false;

        var chordDirection = chord.Divide(length);
        var cross = tangent.Cross(chordDirection);
        var sine = cross.Length;
        if (sine < Line3d.EffectiveZero)
            return false;

        halfChord = length / 2;
        halfSweepCosine = Math.Clamp(tangent.Dot(chordDirection), -1, 1);
        var radius = halfChord / sine;
        var outward = tangent.Cross(cross.Divide(sine));
        var center = start.Along(outward, -radius);
        if (!(radius > 0) || !double.IsFinite(radius) || !Frame3d.TryCreate(center, outward, tangent, out var frame))
            return false;

        arc = new(new Circle3d(frame, radius), 0, 2 * Math.Atan2(sine, halfSweepCosine));
        return true;
    }

    private static bool IsWithinTangentTolerance(Vector3d actual, Vector3d expected, double tolerance)
    {
        const double angularRoundoff = 8 * 2.220446049250313e-16;
        var angle = Math.Atan2(actual.Cross(expected).Length, Math.Abs(actual.Dot(expected)));
        return angle <= tolerance + angularRoundoff;
    }
}
