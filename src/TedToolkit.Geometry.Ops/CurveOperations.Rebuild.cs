// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the portable rebuild and edge fitting entry points in solidcore-ops/src/curve_fit.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class CurveOperations
{
    /// <summary>Rebuilds a clamped polynomial spline in a uniform basis with a certified deviation bound.</summary>
    /// <param name="curve">The input spline in its original parameters.</param>
    /// <param name="degree">The target degree, from one through 16.</param>
    /// <param name="spans">The target span count. Degree plus spans must be between 3 and 4096.</param>
    /// <returns>The fitted spline on [0, 1] and its deviation bound at corresponding normalized parameters.</returns>
    /// <exception cref="ArgumentException">The curve, degree, or span count is invalid.</exception>
    public static (SplineCurveRecord Curve, double DeviationBound) Rebuild(CurveRecord curve, int degree, int spans)
    {
        ArgumentOutOfRangeException.ThrowIfGreaterThan(degree, MaximumEditableSplineDegree);
        if (ReadEditableSpline(curve, out _) is not BSplineCurve { Weights.IsEmpty: true } spline)
            throw new ArgumentException("A clamped polynomial spline is required.", nameof(curve));
        var (fit, bound) = spline.RebuildUniform(degree, spans);
        return ((SplineCurveRecord)CurveConverter.ToRecord(fit), bound);
    }

    /// <summary>Rebuilds a polynomial spline on [0, 1] when its fit meets the certified tolerance and the required end directions.</summary>
    /// <param name="curve">The input clamped polynomial spline in its original parameters.</param>
    /// <param name="degree">The target degree, from one through 16. Prescribed directions require at least two.</param>
    /// <param name="tolerance">The positive finite model-space deviation target.</param>
    /// <param name="startDirection">An optional direction leaving the first point along increasing parameter.</param>
    /// <param name="endDirection">An optional direction entering the last point along increasing parameter.</param>
    /// <param name="cancellationToken">Cancels the fit and its deviation certification.</param>
    /// <returns>The normalized spline on success or the refusal status and the achieved deviation bound.</returns>
    /// <remarks>Fits use at most 4096 controls. A fit with an unresolved end direction or unrepresentable normalized knots returns
    /// <see cref="SplineEditStatus.NoEffect"/>. The deviation bound is computed in the original chart before normalizing the result.</remarks>
    /// <exception cref="ArgumentException">The curve, degree, tolerance, or endpoint direction is invalid.</exception>
    /// <exception cref="ArithmeticException">The fit or its certificate cannot be computed at the available precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static SplineEditResult RebuildWithin(CurveRecord curve, int degree, double tolerance, Vector3d? startDirection = null,
        Vector3d? endDirection = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(curve);
        ArgumentOutOfRangeException.ThrowIfGreaterThan(degree, MaximumEditableSplineDegree);
        if (curve is not SplineCurveRecord || ReadEditableSpline(curve, out _) is not BSplineCurve { Weights.IsEmpty: true } spline)
            throw new ArgumentException("A clamped polynomial spline is required.", nameof(curve));

        var fit = spline.RefitWithin(tolerance, 4096, degree, startDirection, endDirection, cancellationToken);
        if (fit.DeviationBound > tolerance)
            return new(SplineEditStatus.PastTolerance, null, fit.DeviationBound);
        if (!fit.EndsHeld)
            return new(SplineEditStatus.NoEffect, null, fit.DeviationBound);

        BSplineCurve normalized;
        try
        {
            normalized = fit.Curve.Reparameterize(new(0, 1));
        }
        catch (ArithmeticException)
        {
            return new(SplineEditStatus.NoEffect, null, fit.DeviationBound);
        }
        return new(SplineEditStatus.Success, CurveConverter.ToRecord(normalized), fit.DeviationBound);
    }
}

public static partial class BrepOperations
{
    /// <summary>Fits the trimmed polynomial geometry of a recorded edge as a free spline on [0, 1].</summary>
    /// <param name="record">The portable body containing the edge.</param>
    /// <param name="edge">The recorded edge ID.</param>
    /// <param name="degree">The output degree, two or three.</param>
    /// <param name="spans">The maximum span count for exact reuse, or the requested span count for a refit.</param>
    /// <param name="tolerance">The finite nonnegative model distance allowed from the edge.</param>
    /// <returns>The portable spline when it fits, the measured deviation, and whether it is certified.</returns>
    public static (SplineCurveRecord? Curve, double Deviation, bool IsCertified) FitEdgeCurve(BrepRecord record, BrepEdgeId edge,
        int degree, int spans, double tolerance)
    {
        var (curve, deviation, certified) = BrepConverter.ToKernel(record).FitEdgeCurve(edge, degree, spans, tolerance);
        return (curve is null ? null : (SplineCurveRecord)CurveConverter.ToRecord(curve), deviation, certified);
    }
}
