// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts approx_nurbs_with_non_rat_crv in SolidCore's nurbs/crv_approx.rs. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    private const int MaximumGlobalPolynomialFitIntervals = 1 << 17;

    /// <summary>Fits a polynomial spline of the specified degree by sampling and simplifying this curve.</summary>
    /// <param name="tolerance">The finite positive model-space tolerance for selecting samples and removing knots.</param>
    /// <param name="degree">The positive fit degree. Endpoint tangent constraints require at least degree two.</param>
    /// <param name="parameterization">The spacing used for the fit. Null inherits the original parameter values.</param>
    /// <param name="constrainEndpointTangents">Whether to interpolate the endpoint derivatives in the initial fit.
    /// Quadratic fits also protect both derivatives when removing knots.</param>
    /// <param name="cancellationToken">Cancels sampling and knot simplification.</param>
    /// <returns>A polynomial spline on this curve's active domain.</returns>
    /// <remarks>Sampling uses estimated second derivatives on each source span. The tolerance controls the sampled
    /// algorithm. Use the single-argument overload for the certified corresponding-parameter cubic fit.</remarks>
    /// <exception cref="ArgumentException">A tolerance, degree, or spacing is invalid.</exception>
    /// <exception cref="ArithmeticException">Distinct samples, a supported sample count, or a finite fit cannot be obtained.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BSplineCurve ApproximateAsPolynomial(double tolerance, int degree,
        SplineInterpolationParameterization? parameterization = null, bool constrainEndpointTangents = false,
        CancellationToken cancellationToken = default) =>
        FitGlobalPolynomial(this, _knots, Degree, tolerance, degree, parameterization, constrainEndpointTangents,
            SampleNormalizedSpanAcceleration, EvaluateWithDerivative, MeasureFitArcLength, cancellationToken);

    internal static BSplineCurve FitGlobalPolynomial(ICurve3d source, ReadOnlySpan<double> knots, int sourceDegree,
        double tolerance, int degree, SplineInterpolationParameterization? parameterization, bool constrainEndpointTangents,
        Func<ParameterInterval, double> sampleAcceleration,
        Func<double, SplineKnotSide, (Point3d Point, Vector3d Derivative)> evaluateTangent,
        Func<ParameterInterval, double> measureLength, CancellationToken cancellationToken)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (degree < (constrainEndpointTangents ? 2 : 1) || degree > short.MaxValue)
            throw new ArgumentOutOfRangeException(nameof(degree));
        if (parameterization is { } spacing && !Enum.IsDefined(spacing))
            throw new ArgumentOutOfRangeException(nameof(parameterization));
        cancellationToken.ThrowIfCancellationRequested();

        var domain = new ParameterInterval(source.DomainStart, source.DomainEnd);
        if (!double.IsFinite(domain.Length))
            throw new ArithmeticException("The fit requires a finite parameter width.");
        CurveApproximation.ValidateFiniteProjection(source, domain);
        var samples = SampleGlobalPolynomialFit(knots, sourceDegree, tolerance, degree, sampleAcceleration, cancellationToken);
        var points = new Point3d[samples.Length];
        for (var i = 0; i < points.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            points[i] = source.Evaluate(samples[i], SplineKnotSide.Left);
        }
        var sites = parameterization is { } method ? GetInterpolationParameters(points, method, minimumChordLength: 0) : samples;
        var constraintCount = constrainEndpointTangents ? 2 : 0;
        if (degree >= points.Length + constraintCount)
            throw new ArithmeticException("The fit has too few samples for the degree.");

        BSplineCurve seed;
        if (constrainEndpointTangents)
        {
            var first = evaluateTangent(domain.Min, SplineKnotSide.Right).Derivative;
            var last = evaluateTangent(domain.Max, SplineKnotSide.Left).Derivative;
            if (parameterization.HasValue)
            {
                if (!first.TryNormalizeDirection(out var firstDirection) || !last.TryNormalizeDirection(out var lastDirection))
                    throw new ArithmeticException("Reparameterization requires regular endpoint tangents.");
                var length = measureLength(domain);
                first = firstDirection.Scale(length);
                last = lastDirection.Scale(length);
            }
            var fitKnots = AverageInterpolationKnots(sites, degree, 1, 1);
            seed = SolveInterpolatingCurve(points, sites, fitKnots, degree, [first], [last], degree);
        }
        else
        {
            seed = Interpolate(points, sites, degree);
        }
        var fit = seed.SimplifySampledPolynomial(tolerance, constrainEndpointTangents && degree == 2, cancellationToken);
        return parameterization.HasValue ? fit.Reparameterize(domain) : fit;
    }

    private double SampleNormalizedSpanAcceleration(ParameterInterval interval) =>
        Extract(interval).Reparameterize(new(0, 1)).SampleMaximumSecondDerivative();

    private double MeasureFitArcLength(ParameterInterval interval) =>
        GetArcLength(interval, .01, SplineCurveToleranceKind.Relative);

    private static double[] SampleGlobalPolynomialFit(ReadOnlySpan<double> knots, int sourceDegree, double tolerance, int degree,
        Func<ParameterInterval, double> sampleAcceleration, CancellationToken cancellationToken)
    {
        var rate = Math.Pow(1 / tolerance, degree == 1 ? .5 : .34);
        var sites = new List<double> { knots[sourceDegree] };
        for (var span = sourceDegree; span < knots.Length - sourceDegree - 1; span++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var lower = knots[span];
            var upper = knots[span + 1];
            if (lower == upper)
                continue;
            var maximum = sampleAcceleration(new(lower, upper));
            var intervals = Math.Ceiling(rate * Math.Max(degree, Math.Sqrt(.125 * maximum)));
            if (!(intervals <= MaximumGlobalPolynomialFitIntervals - (sites.Count - 1)))
                throw new ArithmeticException("The polynomial fit requires too many samples.");
            var count = (int)intervals;
            var step = (upper - lower) / count;
            for (var i = 1; i < count; i++)
            {
                var parameter = lower + i * step;
                if (!(sites[^1] < parameter && parameter < upper))
                    throw new ArithmeticException("The polynomial fit sample parameters cannot be separated.");
                sites.Add(parameter);
            }
            sites.Add(upper);
        }
        return sites.ToArray();
    }
}
