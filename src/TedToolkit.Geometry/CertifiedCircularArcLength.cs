// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts arc and oriented_arc in SolidCore's surface/extend/measure.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal static class CertifiedCircularArcLength
{
    internal static bool TryEnclose(Interval chord, Interval radius, bool? longArc, out Interval length)
    {
        length = default;
        if (!chord.IsFinite || chord.High < 0 || !radius.IsFinite || !(radius.Low > 0))
            return false;

        var ratio = chord.TightMultiply(.5).TightDivide(radius);
        if (!ratio.IsFinite || ratio.Low > 1)
            return false;
        // Asin is monotone and poorly conditioned near a diameter. Transform both
        // interval endpoints, allowing one ulp for the elementary function.
        var half = Interval.Outward(Math.Asin(Math.Clamp(ratio.Low, 0, 1)), Math.Asin(Math.Clamp(ratio.High, 0, 1)));
        var supplement = Interval.Outward(Math.PI, Math.PI).TightSubtract(half);
        var angle = longArc switch
        {
            true => supplement,
            false => half,
            null => half.Hull(supplement),
        };
        var bounds = angle.TightMultiply(2).TightMultiply(radius);
        length = new(Math.Max(0, bounds.Low), bounds.High);
        return length.IsFinite;
    }
}
