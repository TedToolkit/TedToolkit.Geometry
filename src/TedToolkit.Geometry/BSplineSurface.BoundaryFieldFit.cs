// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts N_CreateDerivField and the endpoint fit in N_FitCrvKnotsAndDerivs, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Optional data at one end of a cross-boundary derivative field.</summary>
/// <param name="TransverseDerivative">
/// The first partial in the increasing fixed-axis direction, or null to use the surface partial.
/// </param>
/// <param name="Twist">The mixed UV partial, or null to use the surface mixed partial.</param>
public readonly record struct BoundaryFieldEndpoint(Vector3d? TransverseDerivative = null, Vector3d? Twist = null);

public sealed partial class BSplineSurface
{
    /// <summary>Interpolates a cross-boundary field with optional endpoint partials and twists.</summary>
    /// <param name="side">The single side where the transverse derivative is sampled.</param>
    /// <param name="start">The optional partial and twist at the lower varying parameter.</param>
    /// <param name="end">The optional partial and twist at the upper varying parameter.</param>
    /// <returns>A vector field as a spline on the active domain of the varying surface axis.</returns>
    /// <remarks>
    /// With no overrides the method returns the exact Cartesian partial field. With overrides it
    /// fits a polynomial spline, using the surface basis along the side and sampling the original
    /// partial at its interior Greville sites. A constrained linear basis is elevated to cubic.
    /// A single quadratic span receives a midpoint knot so its two endpoint twists can be independent.
    /// Partial values use increasing U or V on minimum and maximum sides. Twists use both original
    /// surface parameter units, including on nonunit domains.
    /// </remarks>
    /// <exception cref="ArgumentException">An overridden partial or twist contains a nonfinite component.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The value does not specify a single surface side.</exception>
    /// <exception cref="ArithmeticException">The constrained field cannot be represented on the fitting basis.</exception>
    public BSplineCurve CreateFittedCrossBoundaryDerivativeCurve(SurfaceBoundarySides side,
        BoundaryFieldEndpoint start = default, BoundaryFieldEndpoint end = default)
    {
        if (start == default && end == default)
            return CreateCrossBoundaryDerivativeCurve(side);
        ValidateBoundaryFieldEndpoint(start, nameof(start));
        ValidateBoundaryFieldEndpoint(end, nameof(end));
        var (fixedU, fixedParameter) = side switch
        {
            SurfaceBoundarySides.MinimumU => (true, DomainU.Start),
            SurfaceBoundarySides.MaximumU => (true, DomainU.End),
            SurfaceBoundarySides.MinimumV => (false, DomainV.Start),
            SurfaceBoundarySides.MaximumV => (false, DomainV.End),
            _ => throw new ArgumentOutOfRangeException(nameof(side)),
        };

        var basis = fixedU ? CreateIsoCurveAtU(fixedParameter) : CreateIsoCurveAtV(fixedParameter);
        var domain = new ParameterInterval(basis.DomainStart, basis.DomainEnd);
        basis = basis.Extract(domain);
        if (basis.Degree == 1)
            basis = basis.ElevateDegree(3);
        if (basis.ControlPoints.Length == 3)
        {
            var midpoint = domain.Min + .5 * domain.Length;
            if (!(domain.Min < midpoint && midpoint < domain.Max))
                throw new ArithmeticException("The quadratic field domain cannot represent a midpoint knot.");
            basis = basis.InsertKnot(midpoint);
        }

        var (startPartial, startTwist) = ResolveBoundaryFieldEndpoint(fixedU, fixedParameter, domain.Min, start);
        var (endPartial, endTwist) = ResolveBoundaryFieldEndpoint(fixedU, fixedParameter, domain.Max, end);
        var points = new Point3d[basis.ControlPoints.Length - 2];
        var sites = new double[points.Length];
        points[0] = startPartial.AsPoint();
        points[^1] = endPartial.AsPoint();
        sites[0] = domain.Min;
        sites[^1] = domain.Max;
        for (var i = 1; i < points.Length - 1; i++)
        {
            // The first and last adjacent control rows are reserved for the two twist constraints.
            var t = SplineKnots.Average(basis.Knots.Slice(i + 2, basis.Degree));
            var sample = fixedU ? EvaluateWithDerivatives(fixedParameter, t) : EvaluateWithDerivatives(t, fixedParameter);
            points[i] = (fixedU ? sample.DerivativeU : sample.DerivativeV).AsPoint();
            sites[i] = t;
        }
        return BSplineCurve.SolveInterpolatingCurve(points, sites, basis.Knots, basis.Degree, [startTwist], [endTwist], basis.Degree);
    }

    private (Vector3d Partial, Vector3d Twist) ResolveBoundaryFieldEndpoint(bool fixedU, double fixedParameter,
        double variableParameter, BoundaryFieldEndpoint endpoint)
    {
        if (endpoint is { TransverseDerivative: { } partial, Twist: { } twist })
            return (partial, twist);

        var (u, v) = fixedU ? (fixedParameter, variableParameter) : (variableParameter, fixedParameter);
        Span<Vector3d> jet = stackalloc Vector3d[3];
        EvaluateDerivatives(u, v, 1, 1, jet);
        return (endpoint.TransverseDerivative ?? jet[fixedU ? 1 : 0], endpoint.Twist ?? jet[2]);
    }

    private static void ValidateBoundaryFieldEndpoint(BoundaryFieldEndpoint endpoint, string argument)
    {
        if (endpoint.TransverseDerivative is { IsFinite: false } || endpoint.Twist is { IsFinite: false })
            throw new ArgumentException("Endpoint partials and twists must be finite vectors.", argument);
    }
}
