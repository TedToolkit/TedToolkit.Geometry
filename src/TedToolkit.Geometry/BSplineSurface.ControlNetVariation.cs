// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the control-net route of sm_ComputeNetConstants in SmNurbsSrf.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Estimates chord heights and turning from the whole control net and two sampled surface diagonals.</summary>
    /// <param name="distanceTolerance">The finite, nonnegative minimum distance between retained controls for the turning estimate. Zero retains every nonzero step.</param>
    /// <returns>U and V polygon chord heights and turns, and the largest chord height from the control and sampled diagonals.</returns>
    /// <remarks>Surface samples use the active parameter domain. Diagonal sampling contributes chord height.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The distance tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A position or chord height exceeds the finite coordinate range.</exception>
    public SurfaceVariationEstimate EstimateControlNetVariation(double distanceTolerance = SurfaceNeighborhoodTolerance)
    {
        ValidatePoleTolerance(distanceTolerance, nameof(distanceTolerance));
        var tolerance = ScaledNumber.From(distanceTolerance);
        var countU = ControlPointCountU;
        var countV = ControlPointCountV;
        var alongU = MeasurePolygonVariation(ControlPoints, countV, 1, countU, countV, tolerance);
        var alongV = MeasurePolygonVariation(ControlPoints, countU, countV, countV, 1, tolerance);

        var rectangle = ActiveSurfaceBounds;
        var u = rectangle.U;
        var v = rectangle.V;
        var diagonalCount = Math.Min(countU, countV);
        var diagonal = default(ScaledNumber);
        Span<Point3d> samples = stackalloc Point3d[5];
        for (var index = 0; index < 2; index++)
        {
            var forward = index == 0;
            for (var i = 0; i < samples.Length; i++)
            {
                var fraction = i / 4d;
                samples[i] = Evaluate(u.Evaluate(fraction), v.Evaluate(forward ? fraction : 1 - fraction));
            }
            var sampleHeight = MeasurePolygonChordHeight(samples, samples.Length, 1);
            if (IsShorter(diagonal, sampleHeight))
                diagonal = sampleHeight;

            var controls = forward ? ControlPoints : ControlPoints[(countV - 1)..];
            var controlHeight = MeasurePolygonChordHeight(controls, diagonalCount, forward ? countV + 1 : countV - 1);
            if (IsShorter(diagonal, controlHeight))
                diagonal = controlHeight;
        }
        return new(alongU.Height, alongV.Height, ToFiniteMeasure(diagonal), alongU.Angle, alongV.Angle);
    }
}
