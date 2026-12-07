// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts smgu_BestFitCircleFromPointsTangents in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public readonly partial record struct CircularArc3d
{
    /// <summary>Fits a circular arc through two points, with tangent lines within the specified angular tolerance.</summary>
    /// <param name="start">The first point on the fitted arc.</param>
    /// <param name="startTangent">The direction that orients the arc at the start.</param>
    /// <param name="end">The last point on the fitted arc.</param>
    /// <param name="endTangent">The line direction at the end of the arc. Either orientation is accepted.</param>
    /// <param name="angleToleranceRadians">The maximum tangent line deviation, in radians, at each endpoint.</param>
    /// <param name="arc">The fitted arc on success.</param>
    /// <returns>False for degenerate inputs, a non-finite calculation, or a fit outside tolerance.</returns>
    public static bool TryFitFromTangents(Point3d start, Vector3d startTangent, Point3d end, Vector3d endTangent,
        double angleToleranceRadians, out CircularArc3d arc)
    {
        arc = default;
        if (!double.IsFinite(angleToleranceRadians) || angleToleranceRadians < 0 ||
            !startTangent.TryNormalizeDirection(out var first) || !endTangent.TryNormalizeDirection(out var second))
            return false;

        var chord = end.OffsetFrom(start);
        var length = chord.Length;
        if (!(length > 0) || !double.IsFinite(length))
            return false;

        var chordDirection = chord.Divide(length);
        var centerOffset = chordDirection.Scale(0.5);
        Vector3d normal;
        if (first.Cross(second).TryUnitize(out var tangentNormal))
        {
            // Work in chord units, then snap the first radial line's closest point to the chord bisector.
            var firstLine = new Line3d(default, first.Cross(tangentNormal));
            var secondLine = new Line3d(chordDirection.AsPoint(), second.Cross(tangentNormal));
            if (!firstLine.TryGetClosestParameters(secondLine, out var parameters) ||
                !tangentNormal.Cross(chordDirection).TryUnitize(out var bisector))
                return false;

            var closest = firstLine.Evaluate(parameters.FirstParameter);
            centerOffset = centerOffset.Add(bisector.Scale(closest.OffsetFrom(centerOffset.AsPoint()).Dot(bisector)));
            normal = chordDirection.Cross(bisector);
        }
        else
        {
            if (!first.Cross(chordDirection).TryUnitize(out normal))
                return false;
        }

        var localRadius = centerOffset.Length;
        var radius = localRadius * length;
        var center = start.Along(centerOffset, length);
        var x = centerOffset.Divide(-localRadius);
        var y = normal.Cross(x);
        if (y.Dot(first) < 0)
            y = y.Scale(-1);
        if (!(radius > 0) || !double.IsFinite(radius) || !Frame3d.TryCreate(center, x, y, out var frame))
            return false;

        var endRadial = chordDirection.Subtract(centerOffset);
        var sweep = Math.Atan2(endRadial.Dot(frame.YAxis), endRadial.Dot(frame.XAxis));
        if (sweep < 0)
            sweep += Math.Tau;
        if (!(sweep > 0))
            return false;

        var (sin, cos) = Math.SinCos(sweep);
        var actualEnd = frame.XAxis.Scale(-sin).Add(frame.YAxis.Scale(cos));
        if (!IsWithinTangentTolerance(frame.YAxis, first, angleToleranceRadians) ||
            !IsWithinTangentTolerance(actualEnd, second, angleToleranceRadians))
            return false;

        arc = new(new Circle3d(frame, radius), 0, sweep);
        return true;
    }
}
