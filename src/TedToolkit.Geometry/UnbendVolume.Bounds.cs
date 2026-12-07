// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the image box query in SolidCore's surface/unbend_volume.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class UnbendVolume
{
    private protected override VolumeImageBounds EvaluateImageBounds(VolumeIntervalBox parameters)
    {
        var x = parameters.X;
        var y = parameters.Y;
        var z = parameters.Z;
        // The nearest transverse point can lie in the interior. Corner radii provide the maximum.
        var r0 = double.Hypot(DistanceToZero(x), DistanceToZero(y));
        var r1 = double.Hypot(x.Magnitude, y.Magnitude);
        var radius = new Interval(r0 == 0 ? 0 : Math.BitDecrement(r0), Math.BitIncrement(r1));
        Interval angle;
        if (!x.IsFinite || !y.IsFinite || x.Low < 0 && y.Low <= 0 && y.High >= 0)
            angle = new(-Math.PI, Math.PI);
        else
        {
            var ll = Math.Atan2(y.Low, x.Low);
            var lh = Math.Atan2(y.High, x.Low);
            var hl = Math.Atan2(y.Low, x.High);
            var hh = Math.Atan2(y.High, x.High);
            angle = Interval.Outward(Math.Min(Math.Min(ll, lh), Math.Min(hl, hh)), Math.Max(Math.Max(ll, lh), Math.Max(hl, hh)));
        }
        var projected = new VolumeIntervalBox(radius, VolumeIntervalBox.Multiply(angle, NeutralRadius), z);
        return PlaceImageBounds(parameters, projected, projected, Frame3d.Identity);

        static double DistanceToZero(Interval axis) => axis.Low > 0 ? axis.Low : axis.High < 0 ? -axis.High : 0;
    }
}
