// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmCurve::RemoveDuplicateCurves in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Removes repeated curves by comparing corresponding samples on their natural intervals.</summary>
public static class CurveDeduplication
{
    private static ReadOnlySpan<double> SampleFractions => [0, 1, .456, .687, .231, .744, .355, .899];

    /// <summary>Keeps the first curve in each sampled match in input order.</summary>
    /// <param name="curves">Curves with finite natural intervals. Null entries are skipped.</param>
    /// <param name="tolerance">The finite nonnegative model-space distance allowed at each sampled pair.</param>
    /// <returns>The original surviving curves, with their domains and orientation preserved.</returns>
    /// <remarks>
    /// Each comparison uses the pinned SMLib fractions on both natural domains. Traversal direction and the
    /// relative parameterization determine the sampled positions. Agreement is limited to these eight positions.
    /// Each candidate is compared with earlier survivors. Input curves and their sample evaluations must remain stable
    /// during the call.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is nonfinite or negative.</exception>
    /// <exception cref="ArgumentException">A natural interval is reversed or exceeds the finite parameter range.</exception>
    /// <exception cref="ArithmeticException">A required sample has an undefined position.</exception>
    public static TCurve[] RemoveDuplicates<TCurve>(ReadOnlySpan<TCurve?> curves, double tolerance = 1e-12)
        where TCurve : ICurve3d
    {
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        var survivors = new List<TCurve>();
        var signatures = new List<Point3d[]>();
        var fractions = SampleFractions;
        Span<Point3d> samples = stackalloc Point3d[fractions.Length];
        foreach (var curve in curves)
        {
            if (curve is null)
                continue;
            var start = curve.DomainStart;
            var end = curve.DomainEnd;
            if (!(start <= end && double.IsFinite(end - start)))
                throw new ArgumentException("Each curve requires a finite natural interval.", nameof(curves));

            var domain = ParameterInterval.FromEndpoints(start, end);
            for (var i = 0; i < samples.Length; i++)
            {
                var fraction = fractions[i];
                var side = fraction == 1 && domain.Length > 0 ? SplineKnotSide.Left : SplineKnotSide.Right;
                samples[i] = curve.Evaluate(domain.Evaluate(fraction), side);
                if (!samples[i].IsFinite)
                    throw new ArithmeticException("A curve sample has no finite position.");
            }

            var duplicate = false;
            foreach (var signature in signatures)
            {
                if (!Matches(signature, samples, tolerance))
                    continue;
                duplicate = true;
                break;
            }
            if (duplicate)
                continue;
            survivors.Add(curve);
            signatures.Add(samples.ToArray());
        }
        return survivors.ToArray();
    }

    private static bool Matches(ReadOnlySpan<Point3d> first, ReadOnlySpan<Point3d> second, double tolerance)
    {
        for (var i = 0; i < first.Length; i++)
        {
            if (first[i].OffsetFrom(second[i]).Length > tolerance)
                return false;
        }
        return true;
    }
}
