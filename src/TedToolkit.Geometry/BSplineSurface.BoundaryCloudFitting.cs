// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_FitSrfApproxShape and SmBSplineSurface::CreateFromBoundary in USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>The optional polynomial transverse first-partial fields for a boundary-constrained surface fit.</summary>
/// <param name="MinimumU">The U partial at minimum U as a spline in V.</param>
/// <param name="MaximumU">The U partial at maximum U as a spline in V.</param>
/// <param name="MinimumV">The V partial at minimum V as a spline in U.</param>
/// <param name="MaximumV">The V partial at maximum V as a spline in U.</param>
public readonly record struct SurfaceBoundaryDerivativeFields(
    BSplineCurve? MinimumU = null, BSplineCurve? MaximumU = null,
    BSplineCurve? MinimumV = null, BSplineCurve? MaximumV = null);

public sealed partial class BSplineSurface
{
    /// <summary>Fits a spline surface to four boundary curves and an ordered cloud of interior samples.</summary>
    /// <param name="uAtMinimumV">The boundary in increasing U at minimum V.</param>
    /// <param name="uAtMaximumV">The boundary in increasing U at maximum V.</param>
    /// <param name="vAtMinimumU">The boundary in increasing V at minimum U.</param>
    /// <param name="vAtMaximumU">The boundary in increasing V at maximum U.</param>
    /// <param name="points">Finite sample points in scan order.</param>
    /// <param name="tolerance">The finite positive target for the maximum filtered residual, in model units.</param>
    /// <param name="derivativeFields">Optional constraints in the increasing transverse directions.</param>
    /// <returns>The fitted surface, its residual, and whether the tolerance was met.</returns>
    /// <remarks>
    /// Opposite boundaries retain a common domain, or are mapped to the unit interval when their domains differ.
    /// A supplied field uses the resulting varying domain and transverse parameter units.
    /// When fields are supplied, all curves must be polynomial and the boundary derivatives must agree at
    /// shared corners. The fit infers missing fields and locks only the supplied ones during the final shaping.
    /// With position constraints alone, rational boundaries are approximated by polynomial curves.
    /// </remarks>
    /// <exception cref="ArgumentNullException">A boundary is null.</exception>
    /// <exception cref="ArgumentException">A boundary, derivative field, or sample is invalid or incompatible.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The patch or fit could not be represented in finite double precision.</exception>
    public static SurfaceCloudShapingResult FitFromBoundary(BSplineCurve uAtMinimumV, BSplineCurve uAtMaximumV,
        BSplineCurve vAtMinimumU, BSplineCurve vAtMaximumU, ReadOnlySpan<Point3d> points, double tolerance,
        SurfaceBoundaryDerivativeFields derivativeFields = default)
    {
        ArgumentNullException.ThrowIfNull(uAtMinimumV);
        ArgumentNullException.ThrowIfNull(uAtMaximumV);
        ArgumentNullException.ThrowIfNull(vAtMinimumU);
        ArgumentNullException.ThrowIfNull(vAtMaximumU);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        if (derivativeFields == default)
        {
            var basePatch = CreateCoonsPatch(PolynomialFitBoundary(uAtMinimumV), PolynomialFitBoundary(uAtMaximumV),
                PolynomialFitBoundary(vAtMinimumU), PolynomialFitBoundary(vAtMaximumU));
            return basePatch.ShapeToPointCloud(points, tolerance);
        }

        BSplineCurve?[] supplied = [derivativeFields.MinimumV, derivativeFields.MaximumV,
            derivativeFields.MinimumU, derivativeFields.MaximumU];
        BSplineCurve[] boundaries = [uAtMinimumV, uAtMaximumV, vAtMinimumU, vAtMaximumU];
        if (Array.Exists(boundaries, static curve => !curve.Weights.IsEmpty) ||
            Array.Exists(supplied, static field => field is not null && !field.Weights.IsEmpty))
            throw new ArgumentException("Boundary fits with transverse constraints require polynomial curves.", nameof(derivativeFields));

        var u = BSplineCurve.MakeCompatible(boundaries.AsSpan(0, 2), knotTolerance: 0);
        var v = BSplineCurve.MakeCompatible(boundaries.AsSpan(2, 2), knotTolerance: 0);
        BSplineCurve[] prepared = [u[0], u[1], v[0], v[1]];
        var hasMissingFields = false;
        for (var edge = 0; edge < supplied.Length; edge++)
        {
            if (supplied[edge] is not { } field)
                hasMissingFields = true;
            else if (field.DomainStart != prepared[edge].DomainStart || field.DomainEnd != prepared[edge].DomainEnd)
                throw new ArgumentException("A transverse field must use its prepared boundary's parameter domain.",
                    nameof(derivativeFields));
        }

        var provisional = hasMissingFields
            ? CreateCoonsPatch(u[0], u[1], v[0], v[1]).ShapeToPointCloud(points, tolerance).Surface
            : null;
        var constraints = new CoonsBoundary[4];
        for (var edge = 0; edge < constraints.Length; edge++)
        {
            var field = supplied[edge] ?? FillBoundaryFitField(provisional!, prepared, supplied, edge);
            constraints[edge] = new(prepared[edge], field);
        }

        var patch = CreateCoonsPatch(constraints[0], constraints[1], constraints[2], constraints[3]);
        if (patch.ControlPointCountU == patch.DegreeU + 1)
            patch = patch.InsertKnotU(BoundaryFitMidpoint(patch.DomainU));
        if (patch.ControlPointCountV == patch.DegreeV + 1)
            patch = patch.InsertKnotV(BoundaryFitMidpoint(patch.DomainV));
        return patch.ShapeToPointCloud(points, tolerance, new(
            supplied[2] is null ? 0 : 1, supplied[3] is null ? 0 : 1,
            supplied[0] is null ? 0 : 1, supplied[1] is null ? 0 : 1));
    }

    private static BSplineCurve PolynomialFitBoundary(BSplineCurve curve)
    {
        if (curve.Weights.IsEmpty)
            return curve;
        return curve.ApproximateAsPolynomial(Math.Max(double.Epsilon, 1e-6 * curve.ApproximateLength()));
    }

    private static BSplineCurve FillBoundaryFitField(BSplineSurface provisional, BSplineCurve[] boundaries,
        BSplineCurve?[] supplied, int edge)
    {
        var alongU = edge < 2;
        var end = edge % 2;
        var startEdge = alongU ? 2 : 0;
        var endEdge = startEdge + 1;
        var side = edge switch
        {
            0 => SurfaceBoundarySides.MinimumV,
            1 => SurfaceBoundarySides.MaximumV,
            2 => SurfaceBoundarySides.MinimumU,
            _ => SurfaceBoundarySides.MaximumU,
        };
        var startField = supplied[startEdge];
        var endField = supplied[endEdge];
        if (startField is null && endField is null)
            return provisional.CreateCrossBoundaryDerivativeCurve(side);

        var start = new BoundaryFieldEndpoint(CoonsSplineTangent(boundaries[startEdge], end),
            startField is null ? null : CoonsSplineTangent(startField, end));
        var last = new BoundaryFieldEndpoint(CoonsSplineTangent(boundaries[endEdge], end),
            endField is null ? null : CoonsSplineTangent(endField, end));
        return provisional.CreateFittedCrossBoundaryDerivativeCurve(side, start, last);
    }

    private static double BoundaryFitMidpoint((double Start, double End) domain)
    {
        var value = domain.Start + (domain.End - domain.Start) * .5;
        if (!(domain.Start < value && value < domain.End))
            throw new ArithmeticException("The single-span patch cannot represent an interior midpoint.");
        return value;
    }
}
