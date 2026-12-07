// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts bounds on the directional flux integrand in mass/enclosure.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal static (Interval Height, Interval Error) BoundProjectedVolumeFlux(RoundedSplineControl[] controls,
        int degreeU, int degreeV, double margin, double? referenceHeight = null)
    {
        var patch = OffsetPolynomialPatch.Read(controls, degreeU, degreeV, rational: true);
        var unit = new Bounds2d(0, 0, 1, 1);
        var box = new Bounds2d(-margin, -margin, 1 + margin, 1 + margin);
        var weight = patch.Weight!;
        var range = weight.Restrict(unit, box).Bounds;
        if (!(range.IsFinite && range.Low > 0))
            return (default, new(0, double.PositiveInfinity));

        // In the local coordinates the reduced projected normal is the
        // numerator of X_u Y_v - Y_u X_v over the third power of the weight.
        var normal = patch.ReadReducedNormal().Z.Restrict(unit, box).Bounds
            .TightDivide(range.Square().TightMultiply(range));
        var z = patch.Numerator.Z;
        var pointHeight = controls[0].Project().Z;
        var level = referenceHeight ?? double.Lerp(pointHeight.Low, pointHeight.High, .5);
        if (!(normal.IsFinite && double.IsFinite(level)))
            return (default, new(0, double.PositiveInfinity));
        var remainder = z.Add(weight, -level).Restrict(unit, box).Bounds.TightDivide(range);
        if (!remainder.IsFinite)
            return (default, new(0, double.PositiveInfinity));
        if (referenceHeight.HasValue)
            return (level, ((Interval)remainder.Magnitude).TightMultiply(normal.Magnitude));
        var zRange = z.Restrict(unit, box).Bounds.TightDivide(range);
        if (!zRange.IsFinite)
            return (default, new(0, double.PositiveInfinity));
        if (remainder.Magnitude <= zRange.Magnitude / 8)
            return (level, ((Interval)remainder.Magnitude).TightMultiply(normal.Magnitude));
        return (default, ((Interval)zRange.Magnitude).TightMultiply(normal.Magnitude));
    }
}
