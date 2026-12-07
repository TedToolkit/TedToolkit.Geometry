// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_CrvRemoveKnots and N_CrvRemoveKnotsDerivConstraints in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class HomogeneousBSplineCurve
{
    /// <summary>Removes interior knot copies within a model-space deviation budget.</summary>
    /// <param name="tolerance">The finite, nonnegative deviation allowed from the original curve.</param>
    /// <param name="derivativeOrder">The highest derivative to preserve at selected ends. Zero preserves positions.</param>
    /// <param name="ends">The endpoints with derivative constraints.</param>
    /// <returns>The simplified curve and the number of removed copies. Zero removals return this instance.</returns>
    /// <remarks>
    /// Candidates are ranked by their homogeneous removal residual. Each accepted edit preserves the
    /// degree, active interval, and endpoint positions or poles. A changed unclamped curve is returned
    /// with the active endpoints clamped. The endpoint constraints hold the homogeneous controls and
    /// knots used by the corresponding one-sided derivatives, including at poles.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance, derivative order, or endpoint selection is invalid.</exception>
    /// <exception cref="ArithmeticException">An active endpoint clamp produces nonfinite homogeneous coordinates.</exception>
    public (HomogeneousBSplineCurve Curve, int RemovedCount) RemoveKnots(double tolerance = 5e-6, int derivativeOrder = 0,
        KnotRemovalEndConstraints ends = KnotRemovalEndConstraints.Both)
    {
        ValidateReductionTolerance(tolerance);
        ArgumentOutOfRangeException.ThrowIfNegative(derivativeOrder);
        if (!Enum.IsDefined(ends))
            throw new ArgumentOutOfRangeException(nameof(ends));
        if (_controls.Length == Degree + 1)
            return (this, 0);

        var startOrder = ends is KnotRemovalEndConstraints.Start or KnotRemovalEndConstraints.Both ? derivativeOrder : 0;
        var endOrder = ends is KnotRemovalEndConstraints.End or KnotRemovalEndConstraints.Both ? derivativeOrder : 0;
        var current = ClampEndpoint(atStart: true).ClampEndpoint(atStart: false);
        var removed = 0;
        while (current._controls.Length > Degree + 1)
        {
            HomogeneousBSplineCurve? best = null;
            ScaledNumber bestResidual = default;
            var last = current._controls.Length - 1;
            for (var span = Degree + 1; span <= last; span++)
            {
                var parameter = current._knots[span];
                while (span < last && current._knots[span + 1] == parameter)
                    span++;

                // Follow the native eligibility rules for the final copy of each knot group.
                if (span - Degree <= startOrder || last - span < endOrder)
                    continue;
                try
                {
                    var candidate = current.RecoverWithoutKnot(parameter, batch: true, out var residual);
                    if (candidate is null || (best is not null && bestResidual.MagnitudeWithin(residual)) ||
                        !current.KeepsEndpointStencils(candidate, startOrder, endOrder) || !FitsDeviation(candidate, tolerance))
                        continue;

                    best = candidate;
                    bestResidual = residual;
                    if (residual.IsZero)
                        break;
                }
                catch (ArithmeticException)
                {
                    // Other interior knots may still have a finite, verified removal.
                }
            }

            if (best is null)
                break;
            current = best;
            removed++;
        }
        return removed == 0 ? (this, 0) : (current, removed);
    }

    private bool KeepsEndpointStencils(HomogeneousBSplineCurve candidate, int startOrder, int endOrder)
    {
        var startControls = Math.Min(startOrder, Degree) + 1;
        var endControls = Math.Min(endOrder, Degree) + 1;
        // At a full break a removal can reconcile an independent endpoint control
        // even if the knot index itself is outside the protected portion.
        return _controls.AsSpan(0, startControls).SequenceEqual(candidate._controls.AsSpan(0, startControls)) &&
            _controls.AsSpan(^endControls).SequenceEqual(candidate._controls.AsSpan(^endControls)) &&
            _knots.AsSpan(0, Degree + startControls).SequenceEqual(candidate._knots.AsSpan(0, Degree + startControls)) &&
            _knots.AsSpan(^(Degree + endControls)).SequenceEqual(candidate._knots.AsSpan(^(Degree + endControls)));
    }
}
