// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts sm_ComputeSurfConstants and the surface-evaluation route of sm_ComputeNetConstants in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Estimates chord height and turning from evaluated positions on a five-by-five UV grid.</summary>
    /// <param name="domain">A contained UV rectangle, or null for the active surface rectangle.</param>
    /// <returns>Chord heights from the U, V, and diagonal sample paths, and turning angles along U and V.</returns>
    /// <remarks>Consecutive retained samples must be at least 1e-12 model units apart to contribute a turn.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The rectangle is invalid or outside the active domain.</exception>
    /// <exception cref="ArithmeticException">A sample position or chord height exceeds the finite coordinate range.</exception>
    public SurfaceVariationEstimate EstimateSurfaceVariation(Bounds2d? domain = null)
    {
        var rectangle = ValidateActiveDomain(domain, nameof(domain));
        var u = rectangle.U;
        var v = rectangle.V;
        const int count = 5;
        Span<Point3d> samples = stackalloc Point3d[count * count];
        for (var i = 0; i < count; i++)
        {
            var sampleU = u.Evaluate(i / (count - 1d));
            for (var j = 0; j < count; j++)
                samples[i * count + j] = Evaluate(sampleU, v.Evaluate(j / (count - 1d)));
        }

        var tolerance = ScaledNumber.From(SurfaceEffectiveZero);
        var alongU = MeasurePolygonVariation(samples, count, 1, count, count, tolerance);
        var alongV = MeasurePolygonVariation(samples, count, count, count, 1, tolerance);
        var forward = MeasurePolygonChordHeight(samples, count, count + 1);
        var reverse = MeasurePolygonChordHeight(samples[(count - 1)..], count, count - 1);
        var diagonal = IsShorter(forward, reverse) ? reverse : forward;
        return new(alongU.Height, alongV.Height, ToFiniteMeasure(diagonal), alongU.Angle, alongV.Angle);
    }
}
