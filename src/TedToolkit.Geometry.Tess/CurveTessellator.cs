// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-tess/src/curve.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tess;

/// <summary>The polyline sampled from an independent spatial curve.</summary>
/// <param name="Points">Points in increasing parameter order, including both endpoints.</param>
/// <param name="Limit">The resolution limits that prevented a retained chord from meeting its sampled criteria.</param>
public readonly record struct CurvePolylineSampling(ImmutableArray<Point3d> Points, EdgeSamplingLimitReason Limit);

/// <summary>Samples independent spatial curves using the same chord checks as B-rep edge meshing.</summary>
public static class CurveTessellator
{
    /// <summary>Samples a portable curve over an increasing parameter interval.</summary>
    /// <param name="curve">The spatial curve in its authored parameterization.</param>
    /// <param name="startParameter">The finite parameter of the first point.</param>
    /// <param name="endParameter">The finite parameter of the last point, greater than <paramref name="startParameter"/>.</param>
    /// <param name="chordTolerance">The sampled chord error in model units. A nonpositive or nonfinite value uses 0.05.</param>
    /// <param name="facetAngleRadians">The optional facet turn in radians. A positive finite angle is limited to at least one degree.
    /// The angle applies where the sampled sag exceeds one thousandth of the chord tolerance.</param>
    /// <returns>The sampled points and any resolution limits.</returns>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentException">The curve record or parameter interval is invalid.</exception>
    /// <exception cref="ArithmeticException">A sampled point or error is nonfinite, or the starting segments cannot be separated.</exception>
    /// <exception cref="NotSupportedException">The record does not describe a supported spatial curve.</exception>
    public static CurvePolylineSampling Sample(CurveRecord curve, double startParameter, double endParameter,
        double chordTolerance, double? facetAngleRadians = null)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (!(double.IsFinite(startParameter) && double.IsFinite(endParameter) &&
            endParameter > startParameter && double.IsFinite(endParameter - startParameter)))
            throw new ArgumentOutOfRangeException(nameof(endParameter), "Sampling requires a finite increasing interval.");

        var options = new MeshTolerance(chordTolerance, facetAngleRadians).ToOptions();
        var samples = AdaptiveEdgeSampling.SampleCurve(CurveConverter.ToKernel(curve), new(startParameter, endParameter), options, out var limit);
        return new([.. samples.Select(sample => sample.Point)], limit?.Reason ?? EdgeSamplingLimitReason.None);
    }
}
