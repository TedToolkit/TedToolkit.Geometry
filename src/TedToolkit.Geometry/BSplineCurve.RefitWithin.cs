// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts refit_within in solidcore/src/nurbs/crv_fit/within.rs.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

/// <summary>Reports the last bounded curve refit and its endpoint-direction diagnostics.</summary>
/// <param name="Curve">The fitted polynomial spline over the source's parameter domain.</param>
/// <param name="DeviationBound">A certified upper bound on the distance at corresponding parameters.</param>
/// <param name="FitCount">The number of spline fits considered.</param>
/// <param name="StartReach">The solved length of the first control leg along the prescribed direction, or null.</param>
/// <param name="EndReach">The solved length of the last control leg along the prescribed direction, or null.</param>
/// <param name="StartTurnRadians">The angle of the stored first control leg from the prescribed direction, or null.</param>
/// <param name="EndTurnRadians">The angle of the stored last control leg from the prescribed direction, or null.</param>
public readonly record struct SplineRefitWithinResult(BSplineCurve Curve, double DeviationBound, int FitCount,
    double? StartReach, double? EndReach, double? StartTurnRadians, double? EndTurnRadians)
{
    private const double EndDirectionTolerance = 1e-4 * (Math.PI / 180);

    /// <summary>Gets whether each prescribed end has positive reach and its stored direction is within 0.0001 degrees.</summary>
    public bool EndsHeld => Holds(StartReach, StartTurnRadians) && Holds(EndReach, EndTurnRadians);

    private static bool Holds(double? reach, double? turn) => reach is > 0 && turn is < EndDirectionTolerance ||
        reach is null && turn is null;
}

public sealed partial class BSplineCurve
{
    /// <summary>Refits a clamped polynomial spline by bisecting the spans that need greater accuracy.</summary>
    /// <param name="tolerance">The positive finite target deviation in model units.</param>
    /// <param name="maxControlPoints">The maximum number of controls in a fit, up to 4096.</param>
    /// <param name="degree">The target degree, from one through 17. A prescribed direction requires at least two.</param>
    /// <param name="startDirection">An optional direction leaving the first point in the direction of increasing parameter.</param>
    /// <param name="endDirection">An optional direction entering the last point in the direction of increasing parameter.</param>
    /// <param name="cancellationToken">Cancels sampling, fitting, or deviation certification.</param>
    /// <returns>The last fit and its deviation bound. The bound can exceed the target when the search reaches its limits.</returns>
    /// <remarks>The fit interpolates the two source endpoints. Tighter tolerances follow the same sequence of knot splits.
    /// Check the deviation bound and <see cref="SplineRefitWithinResult.EndsHeld"/> before relying on the fit.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance, degree, or control limit is invalid.</exception>
    /// <exception cref="ArgumentException">The source or an endpoint direction is unsupported.</exception>
    /// <exception cref="ArithmeticException">A fit or certificate cannot be represented at the available precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public SplineRefitWithinResult RefitWithin(double tolerance, int maxControlPoints, int degree = 3,
        Vector3d? startDirection = null, Vector3d? endDirection = null, CancellationToken cancellationToken = default)
    {
        RequirePolynomialDeviationCurve();
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (degree is < 1 or > MaximumDeviationDegree || degree == 1 && (startDirection.HasValue || endDirection.HasValue))
            throw new ArgumentOutOfRangeException(nameof(degree));
        var splitQuadratic = degree == 2 && startDirection.HasValue && endDirection.HasValue;
        var firstSpanCount = splitQuadratic ? 2 : 1;
        if (maxControlPoints < degree + firstSpanCount || maxControlPoints > MaximumRebuildControlPoints)
            throw new ArgumentOutOfRangeException(nameof(maxControlPoints));
        cancellationToken.ThrowIfCancellationRequested();

        var domain = new ParameterInterval(DomainStart, DomainEnd);
        if (!(domain.Length > 0 && double.IsFinite(domain.Length)))
            throw new ArgumentException("The source requires a finite positive parameter interval.");
        var start = ReadRefitDirection(startDirection, domain.Min, SplineKnotSide.Right, nameof(startDirection));
        var end = ReadRefitDirection(endDirection, domain.Max, SplineKnotSide.Left, nameof(endDirection));
        List<double> breaks = [domain.Min, domain.Max];
        if (splitQuadratic)
            breaks.Insert(1, double.Lerp(domain.Min, domain.Max, .5));
        var sites = ReadRefitSamples(breaks, degree) ?? throw new ArgumentException("The source domain is too small to sample.");
        var floor = ReadRefitCertificateFloor(Math.Max(degree, Degree), degree);

        for (var fits = 1; ; fits++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var points = new Point3d[sites.Length];
            for (var i = 0; i < sites.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                points[i] = Evaluate(sites[i], SplineKnotSide.Left);
            }
            var knots = new double[breaks.Count + 2 * degree];
            knots.AsSpan(0, degree).Fill(breaks[0]);
            breaks.CopyTo(knots, degree);
            knots.AsSpan(knots.Length - degree).Fill(breaks[^1]);
            var fit = FitDirectionSamples(points, sites, degree, knots, start, end, cancellationToken);
            var deviations = new double[breaks.Count - 1];
            var bound = GetDeviationBound(fit.Curve, domain, domain, domain, CollectionsMarshal.AsSpan(breaks),
                deviations, cancellationToken);
            var controls = fit.Curve.ControlPoints;
            var result = new SplineRefitWithinResult(fit.Curve, bound, fits, fit.StartReach, fit.EndReach,
                ReadRefitLegTurn(controls[0], controls[1], start), ReadRefitLegTurn(controls[^2], controls[^1], end));
            var startShort = fit.StartReach is <= 0;
            var endShort = fit.EndReach is <= 0;
            if (!startShort && !endShort && bound <= tolerance || tolerance < floor || controls.Length == maxControlPoints)
                return result;

            var split = 0;
            if (!startShort && endShort)
                split = deviations.Length - 1;
            else if (!startShort)
                for (var i = 1; i < deviations.Length; i++)
                    if (deviations[i] > deviations[split])
                        split = i;
            var middle = double.Lerp(breaks[split], breaks[split + 1], .5);
            if (!(breaks[split] < middle && middle < breaks[split + 1]))
                return result;
            breaks.Insert(split + 1, middle);
            if (ReadRefitSamples(breaks, degree) is not { } next)
                return result;
            sites = next;
        }
    }

    private Vector3d? ReadRefitDirection(Vector3d? direction, double parameter, SplineKnotSide side, string name)
    {
        if (direction is not { } given)
            return null;
        if (!given.TryNormalizeDirection(out var unit))
            throw new ArgumentException("An endpoint direction requires a finite nonzero vector.", name);
        var derivative = EvaluateJet(parameter, side).FirstDerivative;
        if (derivative.TryNormalizeDirection(out var tangent) && tangent.Dot(unit) < 0)
            throw new ArgumentException("The given direction opposes the source tangent.", name);
        return unit;
    }

    private double ReadRefitCertificateFloor(int targetDegree, int degree)
    {
        var size = 0d;
        var origin = _controlPoints[0];
        foreach (var point in _controlPoints)
            size = Math.Max(size, point.OffsetFrom(origin).MaximumMagnitude);
        return 2 * (ReadDeviationRoundoff(0, Degree, targetDegree, size) + ReadDeviationRoundoff(0, degree, targetDegree, size) +
            2 * DeviationGamma(2) * size);
    }

    private static double[]? ReadRefitSamples(List<double> breaks, int degree)
    {
        var steps = 2 * (degree + 1) + 1;
        var result = new double[1 + steps * (breaks.Count - 1)];
        result[0] = breaks[0];
        var index = 1;
        for (var span = 1; span < breaks.Count; span++)
        {
            var start = breaks[span - 1];
            var end = breaks[span];
            for (var step = 1; step < steps; step++)
            {
                var value = double.Lerp(start, end, (double)step / steps);
                if (!(result[index - 1] < value && value < end))
                    return null;
                result[index++] = value;
            }
            result[index++] = end;
        }
        return result;
    }

    private static double? ReadRefitLegTurn(Point3d first, Point3d last, Vector3d? direction)
    {
        if (direction is not { } requested)
            return null;
        if (!last.OffsetFrom(first).TryNormalizeDirection(out var stored))
            return Math.PI;
        return Math.Atan2(stored.Cross(requested).Length, stored.Dot(requested));
    }
}
