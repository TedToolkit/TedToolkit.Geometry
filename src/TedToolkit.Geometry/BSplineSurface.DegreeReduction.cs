// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts N_SrfReduceDegree and N_SrfReduceDegreeToTol in USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Attempts to lower the U degree by one while preserving the active UV domain.</summary>
    /// <param name="tolerance">The finite nonnegative model-space deviation allowed at corresponding UV parameters.</param>
    /// <returns>The resulting surface and the number of U degrees removed. Rejection returns this instance and zero.</returns>
    /// <remarks>A successful step clamps the U endpoints and preserves the V knot vector.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    public (BSplineSurface Surface, int ReducedDegrees) ReduceDegreeU(double tolerance) =>
        ReduceDegreeAxis(alongU: true, tolerance);

    /// <summary>Attempts to lower the V degree by one while preserving the active UV domain.</summary>
    /// <param name="tolerance">The finite nonnegative model-space deviation allowed at corresponding UV parameters.</param>
    /// <returns>The resulting surface and the number of V degrees removed. Rejection returns this instance and zero.</returns>
    /// <remarks>A successful step clamps the V endpoints and preserves the U knot vector.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    public (BSplineSurface Surface, int ReducedDegrees) ReduceDegreeV(double tolerance) =>
        ReduceDegreeAxis(alongU: false, tolerance);

    /// <summary>Attempts successive degree reductions on the selected axes.</summary>
    /// <param name="tolerance">The finite nonnegative model-space deviation allowed from this surface at corresponding UV parameters.</param>
    /// <param name="reduceU">Whether to attempt reductions in U.</param>
    /// <param name="reduceV">Whether to attempt reductions in V.</param>
    /// <returns>The last accepted surface and the degree decrease on each axis. A no-op returns this instance.</returns>
    /// <remarks>
    /// The search alternates U and V while both remain eligible. Each axis stops at degree one or the first rejected
    /// reduction. Every accepted candidate is compared to the original input of this call.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    public (BSplineSurface Surface, int ReducedU, int ReducedV) ReduceDegrees(double tolerance,
        bool reduceU = true, bool reduceV = true)
    {
        ValidateDeviationTolerance(tolerance);
        var budget = ScaledNumber.From(tolerance);
        var current = this;
        while (reduceU || reduceV)
        {
            if (reduceU)
            {
                var candidate = TryReduceDegreeStep(current, alongU: true, budget);
                reduceU = candidate is not null;
                current = candidate ?? current;
            }
            if (reduceV)
            {
                var candidate = TryReduceDegreeStep(current, alongU: false, budget);
                reduceV = candidate is not null;
                current = candidate ?? current;
            }
        }
        return (current, DegreeU - current.DegreeU, DegreeV - current.DegreeV);
    }

    private (BSplineSurface Surface, int ReducedDegrees) ReduceDegreeAxis(bool alongU, double tolerance)
    {
        ValidateDeviationTolerance(tolerance);
        var candidate = TryReduceDegreeStep(this, alongU, ScaledNumber.From(tolerance));
        return candidate is null ? (this, 0) : (candidate, 1);
    }

    private BSplineSurface? TryReduceDegreeStep(BSplineSurface current, bool alongU, ScaledNumber budget)
    {
        if ((alongU ? current.DegreeU : current.DegreeV) == 1)
            return null;
        try
        {
            // All lines share the same reduced knots. A line's Cartesian error alone
            // cannot bound the transverse blend when the reduced weights change.
            var candidate = current.EditControlLines(alongU, line => (line.CreateDegreeReductionCandidate(), null)).First;
            if (candidate is null)
                return null;
            var elevated = candidate.ElevateDegreeU(DegreeU).ElevateDegreeV(DegreeV);
            return FitsSurfaceDeviation(elevated, budget) ? candidate : null;
        }
        catch (ArithmeticException)
        {
            // Numerical failure leaves the last verified surface available.
            return null;
        }
    }
}
