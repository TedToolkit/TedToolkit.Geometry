// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts approx_nurbs_with_non_rat_crv in SolidCore's nurbs/crv_approx.rs. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class HomogeneousBSplineCurve
{
    /// <summary>Fits a polynomial spline to the projected curve by sampling and simplifying.</summary>
    /// <inheritdoc cref="BSplineCurve.ApproximateAsPolynomial(double, int, SplineInterpolationParameterization?, bool, CancellationToken)"
    /// path="/param|/returns|/exception"/>
    /// <remarks>The whole interval must have a defined Cartesian projection. Individual controls may
    /// have negative or zero weights. The tolerance determines sampling and knot removal.</remarks>
    public BSplineCurve ApproximateAsPolynomial(double tolerance, int degree = 3,
        SplineInterpolationParameterization? parameterization = null, bool constrainEndpointTangents = false,
        CancellationToken cancellationToken = default) =>
        BSplineCurve.FitGlobalPolynomial(this, _knots, Degree, tolerance, degree, parameterization, constrainEndpointTangents,
            SampleNormalizedSpanAcceleration, EvaluateWithDerivative, MeasureFitArcLength, cancellationToken);

    private double SampleNormalizedSpanAcceleration(ParameterInterval interval)
    {
        var piece = Extract(interval).Reparameterize(new(0, 1));
        if (Degree == 0)
            return 0;
        Span<Vector3d> derivatives = stackalloc Vector3d[2];
        var maximum = 0d;
        for (var i = 0; i <= Degree; i++)
        {
            piece.EvaluateDerivatives(i / (double)Degree, derivatives, SplineKnotSide.Left);
            maximum = Math.Max(maximum, derivatives[1].Length);
        }
        return maximum;
    }

    private double MeasureFitArcLength(ParameterInterval interval) => GetArcLength(interval, .01);
}
