// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the four swept corner arcs in SolidCore's surface/twist_volume.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class TwistVolume
{
    private protected override VolumeImageBounds EvaluateImageBounds(VolumeIntervalBox parameters)
    {
        var angles = VolumeIntervalBox.Multiply(parameters.Z, _rate);
        VolumeIntervalBox projection;
        if (parameters.X.IsFinite && parameters.Y.IsFinite)
        {
            var xBounds = new Interval(double.PositiveInfinity, double.NegativeInfinity);
            var yBounds = xBounds;
            foreach (var x in (ReadOnlySpan<double>)[parameters.X.Low, parameters.X.High])
            foreach (var y in (ReadOnlySpan<double>)[parameters.Y.Low, parameters.Y.High])
            {
                var radius = double.Hypot(x, y);
                if (radius == 0)
                {
                    xBounds = xBounds.Hull(default);
                    yBounds = yBounds.Hull(default);
                    continue;
                }
                if (!double.IsFinite(radius))
                    throw new ArithmeticException("A twist corner radius exceeds the finite range.");
                var (cosine, sine) = VolumeIntervalBox.ReadTrigonometricRanges(angles + Math.Atan2(y, x));
                var magnitude = Interval.Outward(radius, radius);
                xBounds = xBounds.Hull(VolumeIntervalBox.Multiply(magnitude, cosine));
                yBounds = yBounds.Hull(VolumeIntervalBox.Multiply(magnitude, sine));
            }
            projection = new(xBounds, yBounds, parameters.Z);
        }
        else
        {
            var (cosine, sine) = VolumeIntervalBox.ReadTrigonometricRanges(angles);
            var sineNegated = new Interval(-sine.High, -sine.Low);
            projection = new(VolumeIntervalBox.Multiply(parameters.X, cosine) + VolumeIntervalBox.Multiply(parameters.Y, sineNegated),
                VolumeIntervalBox.Multiply(parameters.X, sine) + VolumeIntervalBox.Multiply(parameters.Y, cosine), parameters.Z);
        }
        return PlaceImageBounds(parameters, projection, projection, Frame3d.Identity);
    }
}
