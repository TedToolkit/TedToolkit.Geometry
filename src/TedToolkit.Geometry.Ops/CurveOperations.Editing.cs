// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the portable knot editing rules in solidcore-ops/src/curve_knots.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>The outcome of a certified curve edit.</summary>
public enum SplineEditStatus
{
    /// <summary>The edit produced a curve within the applicable limit.</summary>
    Success,
    /// <summary>The algorithm could not form a candidate.</summary>
    NoEffect,
    /// <summary>The candidate's proved deviation exceeded the requested tolerance.</summary>
    PastTolerance,
}

/// <summary>A portable curve edit and its whole-domain deviation bound.</summary>
/// <param name="Status">The edit outcome.</param>
/// <param name="Curve">The edited curve on success, or null on refusal.</param>
/// <param name="DeviationBound">The measured bound when available. A rational elevation reports no bound.</param>
public readonly record struct SplineEditResult(SplineEditStatus Status, CurveRecord? Curve, double? DeviationBound);

public static partial class CurveOperations
{
    private const int MaximumEditableSplineDegree = 16;

    /// <summary>Inserts one knot into a clamped spline, preserving the parameterized curve.</summary>
    /// <param name="curve">A polynomial or rational spatial spline with clamped ends.</param>
    /// <param name="parameter">The parameter of the new knot, strictly inside the curve domain.</param>
    /// <returns>The spline record with one more knot and control point.</returns>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentException">The spline is invalid or unclamped, the parameter is outside the open domain, or the knot already has degree multiplicity.</exception>
    public static CurveRecord InsertKnot(CurveRecord curve, double parameter) => ReadEditableSpline(curve, out _) switch
    {
        BSplineCurve spline => CurveConverter.ToRecord(spline.InsertKnot(parameter)),
        HomogeneousBSplineCurve spline => CurveConverter.ToRecord(spline.InsertKnot(parameter)),
        _ => throw new InvalidOperationException("The editable curve is not a spline."),
    };

    /// <summary>Splits a clamped spline into two clamped pieces in its original parameters.</summary>
    /// <param name="curve">A polynomial or rational spatial spline with clamped ends.</param>
    /// <param name="parameter">The split parameter, strictly inside the curve domain.</param>
    /// <returns>The lower- and higher-parameter pieces, retaining the degree and parameterized shape.</returns>
    /// <remarks>The first knot strictly within one millionth of the domain length replaces the supplied parameter.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentException">The spline is invalid or unclamped, or the requested or snapped parameter is outside the open domain.</exception>
    public static (CurveRecord Left, CurveRecord Right) SplitAt(CurveRecord curve, double parameter)
    {
        var spline = ReadEditableSpline(curve, out var domain);
        var snapTolerance = 1e-6 * domain.Length;
        (ICurve3d Left, ICurve3d Right) parts = spline switch
        {
            BSplineCurve polynomial => polynomial.Split(parameter, snapTolerance),
            HomogeneousBSplineCurve homogeneous => homogeneous.Split(parameter, snapTolerance),
            _ => throw new InvalidOperationException("The editable curve is not a spline."),
        };
        return (CurveConverter.ToRecord(parts.Left), CurveConverter.ToRecord(parts.Right));
    }

    /// <summary>Removes one copy of an interior knot when the certified deviation fits the requested tolerance.</summary>
    /// <param name="curve">The clamped polynomial spline.</param>
    /// <param name="parameter">The value of an existing interior knot.</param>
    /// <param name="tolerance">The finite nonnegative deviation limit in model units.</param>
    /// <returns>The edited curve or the reason for refusing it, with any measured bound.</returns>
    /// <exception cref="ArgumentException">The curve, knot, or tolerance is invalid.</exception>
    public static SplineEditResult RemoveKnot(CurveRecord curve, double parameter, double tolerance)
    {
        if (ReadEditableSpline(curve, out _) is not BSplineCurve { Weights.IsEmpty: true } spline)
            throw new ArgumentException("The removal certificate requires a polynomial spline.", nameof(curve));
        spline.TryRemoveKnotCertified(parameter, tolerance, out var edited, out var bound);
        return ReadCertifiedEdit(edited, bound);
    }

    /// <summary>Raises a clamped spline's degree, or lowers a polynomial spline's degree within the certified tolerance.</summary>
    /// <param name="curve">The clamped polynomial or rational spline.</param>
    /// <param name="degree">The requested degree from one through 16.</param>
    /// <param name="tolerance">The finite nonnegative deviation limit applied to degree reductions.</param>
    /// <returns>The edit outcome. An unchanged degree returns the supplied record with a zero bound.</returns>
    /// <exception cref="ArgumentException">The curve, degree, or tolerance is invalid, or a rational reduction was requested.</exception>
    public static SplineEditResult SetDegree(CurveRecord curve, int degree, double tolerance)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(degree, 1);
        ArgumentOutOfRangeException.ThrowIfGreaterThan(degree, MaximumEditableSplineDegree);
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var spline = ReadEditableSpline(curve, out _);
        var sourceDegree = spline is BSplineCurve cartesian ? cartesian.Degree : ((HomogeneousBSplineCurve)spline).Degree;
        if (degree == sourceDegree)
            return new(SplineEditStatus.Success, curve, 0);

        if (spline is BSplineCurve { Weights.IsEmpty: true } polynomial)
        {
            if (degree > sourceDegree)
            {
                var raised = polynomial.ElevateDegree(degree);
                return ReadCertifiedEdit(raised, polynomial.GetCertifiedDeviationBound(raised));
            }
            polynomial.TryReduceDegreeCertified(degree, tolerance, out var edited, out var bound);
            return ReadCertifiedEdit(edited, bound);
        }

        if (degree < sourceDegree)
            throw new ArgumentException("Degree reduction requires a polynomial spline.", nameof(curve));
        ICurve3d rational = spline is BSplineCurve weighted
            ? weighted.ElevateDegree(degree)
            : ((HomogeneousBSplineCurve)spline).ElevateDegree(degree);
        return ReadCertifiedEdit(rational, null);
    }

    private static SplineEditResult ReadCertifiedEdit(ICurve3d? edited, double? bound) => edited is not null
        ? new(SplineEditStatus.Success, CurveConverter.ToRecord(edited), bound)
        : new(bound.HasValue ? SplineEditStatus.PastTolerance : SplineEditStatus.NoEffect, null, bound);

    private static ICurve3d ReadEditableSpline(CurveRecord curve, out ParameterInterval domain)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (curve is not (SplineCurveRecord or HomogeneousSplineCurveRecord))
            throw new ArgumentException("A spatial spline record is required.", nameof(curve));

        var spline = CurveConverter.ToKernel(curve);
        switch (spline)
        {
            case BSplineCurve polynomial when polynomial.IsClamped && polynomial.Degree <= MaximumEditableSplineDegree:
                domain = new(polynomial.DomainStart, polynomial.DomainEnd);
                return polynomial;
            case HomogeneousBSplineCurve homogeneous when homogeneous.Degree is > 0 and <= MaximumEditableSplineDegree &&
                homogeneous.Knots[0] == homogeneous.DomainStart && homogeneous.Knots[^1] == homogeneous.DomainEnd:
                domain = new(homogeneous.DomainStart, homogeneous.DomainEnd);
                return homogeneous;
            default:
                throw new ArgumentException("Knot editing requires a positive-degree spline with clamped ends.", nameof(curve));
        }
    }
}
