// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_CrvElevateDegree and N_BezElevateDegree in USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Raises the degree while preserving the curve in its active parameterization.</summary>
    /// <param name="targetDegree">The resulting degree, at least the current degree.</param>
    /// <returns>The elevated curve, or this instance when the requested degree is already present.</returns>
    /// <remarks>
    /// A positive elevation clamps the active endpoints and increases every retained knot multiplicity
    /// by the degree increment. Interior breaks remain independent on their two sides.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The degree is too small or the elevated knot vector would exceed the supported array size.</exception>
    /// <exception cref="ArithmeticException">Elevation cannot represent the resulting controls or weights.</exception>
    public BSplineCurve ElevateDegree(int targetDegree)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(targetDegree, Degree);
        if (targetDegree == Degree)
            return this;

        var source = ClampEndpoint(atStart: true).ClampEndpoint(atStart: false);
        var (knots, sections) = SplineDegreeElevation.Prepare(source._knots, Degree, targetDegree);
        var points = new Point3d[knots.Length - targetDegree - 1];
        var weights = source._weights.Length == 0 ? [] : new double[points.Length];
        var bezier = new HomogeneousControl[Degree + 1];
        var carry = new HomogeneousControl[Degree + 1];
        var elevated = new HomogeneousControl[targetDegree + 1];

        foreach (var section in sections)
        {
            var sourcePoints = source._controlPoints.AsSpan(section.SourceStart, section.SourceLength - Degree - 1);
            ReadOnlySpan<double> sourceWeights = weights.Length == 0 ? [] : source._weights.AsSpan(section.SourceStart, sourcePoints.Length);
            var targetPoints = points.AsSpan(section.TargetStart, section.TargetLength - targetDegree - 1);
            Span<double> targetWeights = weights.Length == 0 ? [] : weights.AsSpan(section.TargetStart, targetPoints.Length);
            var sourceKnots = source._knots.AsSpan(section.SourceStart, section.SourceLength);
            var targetKnots = knots.AsSpan(section.TargetStart, section.TargetLength);
            var scale = ControlNetScale.Create(sourcePoints, sourceWeights);
            var normalized = new HomogeneousControl[sourcePoints.Length];
            for (var i = 0; i < normalized.Length; i++)
                normalized[i] = scale.Normalize(sourcePoints[i], sourceWeights.IsEmpty ? 1 : sourceWeights[i]);

            var controls = new HomogeneousControl[targetPoints.Length];
            SplineDegreeElevation.ElevateSection<HomogeneousControl>(sourceKnots, normalized, targetKnots, controls, bezier, carry, elevated);
            targetPoints[0] = sourcePoints[0];
            targetPoints[^1] = sourcePoints[^1];
            if (!sourceWeights.IsEmpty)
            {
                targetWeights[0] = sourceWeights[0];
                targetWeights[^1] = sourceWeights[^1];
            }

            for (var i = 1; i < targetPoints.Length - 1; i++)
            {
                var copied = SplineDegreeElevation.FindCopiedControl(sourceKnots, Degree, targetKnots, targetDegree, i);
                if (copied >= 0)
                {
                    targetPoints[i] = sourcePoints[copied];
                    if (!targetWeights.IsEmpty)
                        targetWeights[i] = sourceWeights[copied];
                    continue;
                }
                var control = sourceWeights.IsEmpty ? controls[i] with { Weight = 1 } : controls[i];
                var (point, weight) = scale.Restore(control);
                targetPoints[i] = point;
                if (!targetWeights.IsEmpty)
                    targetWeights[i] = weight;
            }
        }

        return FromControlNet(targetDegree, points, knots, weights);
    }
}
