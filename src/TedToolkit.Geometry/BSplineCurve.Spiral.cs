// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts approx_spiral in nurbs/spiral.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    // nurbs/spiral.rs::approx_spiral retains CURVE_CPT_LIMIT - 6 independently of placed helix refinement.
    private const int MaximumSpiralSpans = 1000 - 6;

    // Keep each allocation, including the five diagonals of the interpolation matrix,
    // within the reference implementation's one-gibibyte per-allocation budget.
    private const int MaximumSpiralPointCount = (1 << 30) / (5 * sizeof(double)) - 2;

    /// <summary>Interpolates or adaptively fits a cubic conical spiral about the world Z axis.</summary>
    /// <param name="height">The finite positive height along Z, at least the spiral model tolerance of 1e-7.</param>
    /// <param name="startRadius">The radius at zero height. A value in [-1e-7, 1e-7) collapses to zero.</param>
    /// <param name="endRadius">The radius at full height. At least one radius must reach 1e-7.</param>
    /// <param name="turns">The finite positive turn count, at least 1e-7.</param>
    /// <param name="rightHanded">Whether the spiral winds from positive X toward positive Y.</param>
    /// <param name="interpolationPointCount">The number of equally spaced angles to interpolate, including both ends.
    /// Supply null for adaptive fitting.</param>
    /// <param name="tolerance">The adaptive target for midpoint radial deviation, floored at 1e-6 model units.</param>
    /// <returns>The unit-domain cubic, its actual interpolation point count, its largest midpoint radial
    /// deviation, and whether adaptive fitting stopped at the refinement limit before reaching the target.</returns>
    /// <remarks>The endpoint derivatives match the analytical spiral. Radial deviation is sampled at the knot
    /// span midpoints at matching Z. Adaptive fitting doubles the span count up to 994 spans. If the initial
    /// count is already at or above that limit it is tested once.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A dimension, tolerance or point count is invalid.</exception>
    /// <exception cref="ArithmeticException">The fit cannot be represented at the available precision.</exception>
    public static (BSplineCurve Curve, int InterpolationPointCount, double MaximumMidpointRadialDeviation, bool ReachedRefinementLimit)
        ApproximateSpiral(double height, double startRadius, double endRadius, double turns, bool rightHanded = true,
            int? interpolationPointCount = null, double tolerance = MinimumHelixTolerance)
    {
        if (!(height >= MinimumHelixDimension && double.IsFinite(height)))
            throw new ArgumentOutOfRangeException(nameof(height));
        if (!(startRadius >= -MinimumHelixDimension && double.IsFinite(startRadius)))
            throw new ArgumentOutOfRangeException(nameof(startRadius));
        if (!(endRadius >= -MinimumHelixDimension && double.IsFinite(endRadius)) || Math.Max(startRadius, endRadius) < MinimumHelixDimension)
            throw new ArgumentOutOfRangeException(nameof(endRadius));
        var angle = Math.Tau * turns;
        if (!(turns >= MinimumHelixDimension && double.IsFinite(angle)))
            throw new ArgumentOutOfRangeException(nameof(turns));
        if (interpolationPointCount is < 2 or > MaximumSpiralPointCount)
            throw new ArgumentOutOfRangeException(nameof(interpolationPointCount));
        var adaptive = !interpolationPointCount.HasValue;
        var spanEstimate = adaptive ? Math.Truncate(8 * turns + .99) : interpolationPointCount.GetValueOrDefault() - 1d;
        if (spanEstimate < 1 || spanEstimate >= MaximumSpiralPointCount)
            throw new ArgumentOutOfRangeException(nameof(turns), "The adaptive seed needs at least one span and must fit the allocation limit.");
        if (adaptive && !double.IsFinite(tolerance))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        var spiral = new HelixParameters(height, startRadius < MinimumHelixDimension ? 0 : startRadius,
            endRadius < MinimumHelixDimension ? 0 : endRadius, rightHanded ? angle : -angle);
        tolerance = Math.Max(tolerance, MinimumHelixTolerance);
        var spans = (int)spanEstimate;
        while (true)
        {
            var curve = InterpolateHelix(spiral, spans);
            var deviation = 0d;
            for (var i = 0; i < spans; i++)
                deviation = Math.Max(deviation, HelixMidpointRadialDeviation(curve, spiral, i, spans));
            if (!double.IsFinite(deviation))
                throw new ArithmeticException("The spiral radial deviation exceeds the finite coordinate range.");
            var missed = adaptive && deviation >= tolerance;
            if (!missed || spans >= MaximumSpiralSpans)
                return (curve, spans + 1, deviation, missed);
            spans = Math.Min(2 * spans, MaximumSpiralSpans);
        }
    }
}
