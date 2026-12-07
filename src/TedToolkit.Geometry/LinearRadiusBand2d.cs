// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/geom/segment_band.rs.

namespace TedToolkit.Geometry;

/// <summary>A finite axis with linearly interpolated radius and round caps.</summary>
/// <param name="First">The first point of the axis.</param>
/// <param name="Last">The last point of the axis.</param>
/// <param name="FirstRadius">The nonnegative radius at the first point, also used for a collapsed axis.</param>
/// <param name="LastRadius">The nonnegative radius at the last point.</param>
public readonly record struct LinearRadiusBand2d(Point2d First, Point2d Last, double FirstRadius, double LastRadius)
{
    /// <summary>Gets a point where the finite trace contacts the band, or null when there is no contact or the inputs are invalid.</summary>
    /// <param name="start">The first point of the trace.</param>
    /// <param name="end">The last point of the trace.</param>
    /// <remarks>Minimizes squared distance to the nearest axis point minus its squared radius along the trace.</remarks>
    public Point2d? FindContact(Point2d start, Point2d end)
    {
        if (!start.IsFinite || !end.IsFinite || !First.IsFinite || !Last.IsFinite ||
            !(FirstRadius >= 0 && LastRadius >= 0 && double.IsFinite(FirstRadius) && double.IsFinite(LastRadius)))
            return null;

        var trace = end.OffsetFrom(start);
        var axis = Last.OffsetFrom(First);
        var squared = axis.LengthSquared;
        var at = squared > 0 ? start.OffsetFrom(First).Dot(axis) / squared : 0;
        var speed = squared > 0 ? trace.Dot(axis) / squared : 0;
        if (!double.IsFinite(at) || !double.IsFinite(speed))
            return null;

        Span<double> cuts = [0, 0, 1, 1];
        if (speed != 0)
        {
            var first = Math.Clamp(-at / speed, 0, 1);
            var second = Math.Clamp((1 - at) / speed, 0, 1);
            cuts[1] = Math.Min(first, second);
            cuts[2] = Math.Max(first, second);
        }
        var origin = First;
        var radius = FirstRadius;
        var rise = LastRadius - radius;
        var best = double.PositiveInfinity;
        Point2d? contact = null;
        for (var i = 0; i < cuts.Length - 1; i++)
        {
            var low = cuts[i];
            var high = cuts[i + 1];
            if (low == high)
                continue;
            var first = Sample(low);
            var last = Sample(high);
            var step = last.Offset - first.Offset;
            var radiusStep = last.Radius - first.Radius;
            var curvature = step.LengthSquared - radiusStep * radiusStep;
            var parameter = low;
            if (curvature > 0)
            {
                var slope = first.Offset.Dot(step) - first.Radius * radiusStep;
                parameter += (high - low) * Math.Clamp(-slope / curvature, 0, 1);
            }
            else if (!(Gap(first) <= Gap(last)))
            {
                parameter = high;
            }
            var gap = Gap(Sample(parameter));
            if (gap <= 0 && gap < best)
            {
                best = gap;
                contact = start.Along(trace, parameter);
            }
        }
        return contact;

        (Vector2d Offset, double Radius) Sample(double parameter)
        {
            var axisParameter = Math.Clamp(at + parameter * speed, 0, 1);
            return (start.Along(trace, parameter).OffsetFrom(origin.Along(axis, axisParameter)), radius + rise * axisParameter);
        }

        static double Gap((Vector2d Offset, double Radius) item) => item.Offset.LengthSquared - item.Radius * item.Radius;
    }
}
