// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts N_SrfRemoveKnotConditional and N_SrfRemoveKnotsConstraints in USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Attempts to remove copies of an interior U knot within a model-space tolerance.</summary>
    /// <param name="parameter">The exact knot value, strictly inside the active U domain.</param>
    /// <param name="tolerance">The finite nonnegative deviation allowed from this surface at corresponding UV parameters.</param>
    /// <param name="count">The maximum number of copies to remove.</param>
    /// <returns>The resulting surface and the number of copies removed. A no-op returns this instance.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance, count, or parameter of a nonzero request is invalid.</exception>
    public (BSplineSurface Surface, int RemovedCount) RemoveKnotU(double parameter, double tolerance, int count = 1) =>
        RemoveKnot(true, parameter, tolerance, count);

    /// <summary>Attempts to remove copies of an interior V knot within a model-space tolerance.</summary>
    /// <param name="parameter">The exact knot value, strictly inside the active V domain.</param>
    /// <param name="tolerance">The finite nonnegative deviation allowed from this surface at corresponding UV parameters.</param>
    /// <param name="count">The maximum number of copies to remove.</param>
    /// <returns>The resulting surface and the number of copies removed. A no-op returns this instance.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance, count, or parameter of a nonzero request is invalid.</exception>
    public (BSplineSurface Surface, int RemovedCount) RemoveKnotV(double parameter, double tolerance, int count = 1) =>
        RemoveKnot(false, parameter, tolerance, count);

    /// <summary>Simplifies the selected axes within a model-space deviation tolerance.</summary>
    /// <param name="tolerance">The finite nonnegative deviation allowed from this surface at corresponding UV parameters.</param>
    /// <param name="removeU">Whether to attempt interior U removals.</param>
    /// <param name="removeV">Whether to attempt interior V removals.</param>
    /// <param name="protectedKnotsU">Finite exact U knot values whose copies are retained.</param>
    /// <param name="protectedKnotsV">Finite exact V knot values whose copies are retained.</param>
    /// <returns>The resulting surface and the number of copies removed on each axis. A no-op returns this instance.</returns>
    /// <remarks>Each accepted net must fit the original deviation budget. Active domains and exterior knots are preserved.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or nonfinite.</exception>
    /// <exception cref="ArgumentException">A protected value is nonfinite.</exception>
    public (BSplineSurface Surface, int RemovedU, int RemovedV) RemoveKnots(double tolerance = 5e-6,
        bool removeU = true, bool removeV = true,
        ReadOnlySpan<double> protectedKnotsU = default, ReadOnlySpan<double> protectedKnotsV = default)
    {
        ValidateDeviationTolerance(tolerance);
        ValidateProtectedKnots(protectedKnotsU, nameof(protectedKnotsU));
        ValidateProtectedKnots(protectedKnotsV, nameof(protectedKnotsV));
        var current = this;
        var removedU = 0;
        var removedV = 0;
        var budget = ScaledNumber.From(tolerance);
        while (true)
        {
            var best = new RemovalCandidate(null, double.PositiveInfinity, false);
            // SMLib prefers V when the lowest residuals on both axes are equal.
            if (removeV)
                FindBestRemoval(current, false, protectedKnotsV, budget, ref best);
            if (removeU)
                FindBestRemoval(current, true, protectedKnotsU, budget, ref best);
            if (best.Surface is not { } candidate)
                return (current, removedU, removedV);
            current = candidate;
            if (best.AlongU)
                removedU++;
            else
                removedV++;
        }
    }

    private (BSplineSurface Surface, int RemovedCount) RemoveKnot(bool alongU, double parameter, double tolerance, int count)
    {
        ValidateDeviationTolerance(tolerance);
        ArgumentOutOfRangeException.ThrowIfNegative(count);
        if (count == 0)
            return (this, 0);
        var domain = alongU ? DomainU : DomainV;
        if (!(domain.Start < parameter && parameter < domain.End))
            throw new ArgumentOutOfRangeException(nameof(parameter), "The knot must be strictly inside the active domain.");

        var knots = alongU ? _knotsU : _knotsV;
        var degree = alongU ? DegreeU : DegreeV;
        var span = SplineBasis.FindSpan(knots, degree, parameter);
        var copies = SplineKnots.CountCopiesEndingAt(knots, parameter, span);
        var current = this;
        var budget = ScaledNumber.From(tolerance);
        var removed = 0;
        for (; removed < Math.Min(count, copies); removed++)
        {
            var candidate = current.RecoverSurfaceRemoval(alongU, parameter, batch: false).Surface;
            if (candidate is null || !FitsSurfaceDeviation(candidate, budget))
                break;
            current = candidate;
        }
        return (current, removed);
    }

    private void FindBestRemoval(BSplineSurface current, bool alongU, ReadOnlySpan<double> protectedKnots,
        ScaledNumber budget, ref RemovalCandidate best)
    {
        var knots = alongU ? current._knotsU : current._knotsV;
        var degree = alongU ? DegreeU : DegreeV;
        var last = knots.Length - degree - 1;
        for (var i = degree + 1; i < last && best.Residual != 0; i++)
        {
            var parameter = knots[i];
            if (parameter == knots[i - 1] || parameter == knots[last] || protectedKnots.Contains(parameter))
                continue;
            var candidate = current.RecoverSurfaceRemoval(alongU, parameter, batch: true);
            if (candidate.Surface is { } surface && candidate.Residual < best.Residual && FitsSurfaceDeviation(surface, budget))
                best = candidate;
        }
    }

    private RemovalCandidate RecoverSurfaceRemoval(bool alongU, double parameter, bool batch)
    {
        var residual = 0d;
        var result = EditControlLines(alongU, line =>
        {
            var (recovered, count) = line.RemoveKnotCore(parameter, double.MaxValue, 1, batch, out var lineResidual);
            residual = Math.Max(residual, lineResidual);
            return (count == 1 ? recovered : null, null);
        }).First;
        return new(result, residual, alongU);
    }

    private static void ValidateProtectedKnots(ReadOnlySpan<double> knots, string argument)
    {
        foreach (var knot in knots)
            if (!double.IsFinite(knot))
                throw new ArgumentException("Protected knot values must be finite.", argument);
    }

    private readonly record struct RemovalCandidate(BSplineSurface? Surface, double Residual, bool AlongU);
}
