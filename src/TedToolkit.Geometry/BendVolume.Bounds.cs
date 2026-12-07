// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the annular sector and primary-period trim in SolidCore's surface/bend_volume.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BendVolume
{
    /// <summary>Trims a parameter box to the radial half space and folds its angular interval into the primary period.</summary>
    /// <param name="parameterBox">The ordered input box, with encoded unbounded ends permitted.</param>
    /// <param name="trimmed">The trimmed box, or the initial box if the radial interval is completely excluded.</param>
    /// <returns>True when at least one radius remains. A wrapped interval crossing the seam covers the full primary period.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The box is invalid.</exception>
    public bool TryTrimParameterBounds(Bounds3d parameterBox, out Bounds3d trimmed)
    {
        var parameters = ReadParameterBox(parameterBox);
        trimmed = default;
        if (parameters.X.High < SingularityTolerance)
            return false;
        var radial = new Interval(Math.Max(SingularityTolerance, parameters.X.Low), parameters.X.High);
        var axial = parameters.Z;
        var sweep = parameters.Y;
        var half = Math.PI * NeutralRadius;
        var period = 2 * half;
        if (double.IsFinite(period))
        {
            var width = sweep.High - sweep.Low;
            if (!sweep.IsFinite || width >= period)
                sweep = new(-half, half);
            else if (sweep.Low < -half || sweep.High > half)
            {
                var middle = (sweep.Low + width / 2) % period;
                if (middle < -half)
                    middle += period;
                else if (middle >= half)
                    middle -= period;
                var low = middle - width / 2;
                var high = middle + width / 2;
                sweep = low >= -half - EffectiveZero && high <= half + EffectiveZero
                    ? new(Math.Min(half, Math.Max(-half, low)), Math.Max(-half, Math.Min(half, high)))
                    : new(-half, half);
            }
        }
        trimmed = new VolumeIntervalBox(radial, sweep, axial).Encode();
        return true;
    }

    private protected override VolumeImageBounds EvaluateImageBounds(VolumeIntervalBox parameters)
    {
        var sweep = parameters.Y;
        var angles = sweep == default ? default : Interval.Outward(sweep.Low / NeutralRadius, sweep.High / NeutralRadius);
        var aligned = Sector(angles);
        if (!angles.IsFinite || angles.Magnitude > 1e12)
            return PlaceImageBounds(parameters, aligned, aligned, Frame3d.Identity);

        var middle = angles.Low / 2 + angles.High / 2;
        var (sine, cosine) = Math.SinCos(middle);
        var half = Math.Max(middle - angles.Low, angles.High - middle);
        var aboutMiddle = Sector(half == 0 ? default : Interval.Outward(-half, half));
        _ = Frame3d.TryCreate(default, new(cosine, sine, 0), new(-sine, cosine, 0), out var frame);
        return PlaceImageBounds(parameters, aligned, aboutMiddle, frame);

        VolumeIntervalBox Sector(Interval range)
        {
            var (c, s) = VolumeIntervalBox.ReadTrigonometricRanges(range);
            return new(VolumeIntervalBox.Multiply(parameters.X, c), VolumeIntervalBox.Multiply(parameters.X, s), parameters.Z);
        }
    }
}
