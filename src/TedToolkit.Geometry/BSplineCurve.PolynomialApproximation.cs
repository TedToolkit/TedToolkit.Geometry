// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmBSplineCurve::ApproximateRationalCurve and the inherited cubic path of
// N_ApproxNurbsWithNonRatCrv in USD BRep v1.0.2. See NOTICE.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    private const int PolynomialApproximationDegree = 3;
    private const int MaximumPolynomialFitSites = 1_024;

    /// <summary>Approximates a rational spline with a polynomial cubic B-spline at the original parameters.</summary>
    /// <param name="tolerance">The finite positive model-space deviation allowed between corresponding curve points.</param>
    /// <returns>A clamped polynomial cubic on the same active domain.</returns>
    /// <remarks>
    /// The fit retains one-sided endpoint positions and first derivatives, including at internal creases and
    /// positional breaks. Sampling follows the source knots and the second-derivative estimate on each span.
    /// A Bézier control-hull bound checks the positional deviation over the full domain.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="InvalidOperationException">The source has no rational weights.</exception>
    /// <exception cref="ArithmeticException">A fit within the tolerance cannot be represented.</exception>
    public BSplineCurve ApproximateAsPolynomial(double tolerance)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (_weights.Length == 0)
            throw new InvalidOperationException("Polynomial approximation requires a rational curve.");

        var domain = new ParameterInterval(DomainStart, DomainEnd);
        var source = IsClamped ? this : Extract(domain);
        if (Degree <= PolynomialApproximationDegree && !source._weights.AsSpan().ContainsAnyExcept(source._weights[0]))
            return FromControlNet(Degree, source._controlPoints, source._knots, []).ElevateDegree(PolynomialApproximationDegree);

        var knots = new List<double>();
        var points = new List<Point3d>();
        var start = source.DomainStart;
        var breakAtStart = false;
        for (var first = Degree + 1; first < source._controlPoints.Length;)
        {
            var last = first + 1;
            while (last < source._controlPoints.Length && source._knots[last] == source._knots[first])
                last++;
            if (last - first >= Degree)
            {
                var end = source._knots[first];
                var run = source.Extract(new(start, end)).FitPolynomialRun(tolerance);
                AppendPolynomialPieces(run, breakAtStart, knots, points);
                start = end;
                breakAtStart = last - first > Degree;
            }
            first = last;
        }
        var finalSource = start == domain.Min ? source : source.Extract(new(start, domain.Max));
        var final = finalSource.FitPolynomialRun(tolerance);
        if (points.Count == 0)
            return final;
        AppendPolynomialPieces(final, breakAtStart, knots, points);
        var result = FromControlNet(PolynomialApproximationDegree, CollectionsMarshal.AsSpan(points), CollectionsMarshal.AsSpan(knots), []);
        if (!source.FitsPolynomialCurve(result, tolerance))
            throw new ArithmeticException("The joined polynomial fit exceeds the requested deviation.");
        return result;
    }

    private BSplineCurve FitPolynomialRun(double tolerance)
    {
        try
        {
            var sites = SamplePolynomialCurveSites(tolerance);
            if (sites.Length != 0 && FitPolynomialSamples(sites, tolerance) is { } fit)
                return fit;
        }
        catch (ArithmeticException)
        {
            // Local piecewise fits can still resolve curves with poorly scaled global interpolation knots.
        }
        return FitPolynomialBySubdivision(tolerance);
    }

    private BSplineCurve? FitPolynomialSamples(double[] sites, double tolerance)
    {
        var samples = new Point3d[sites.Length];
        for (var i = 0; i < sites.Length; i++)
            samples[i] = Evaluate(sites[i]);
        var start = EvaluateWithDerivative(DomainStart).Derivative;
        var end = EvaluateWithDerivative(DomainEnd, SplineKnotSide.Left).Derivative;
        var knots = AverageInterpolationKnots(sites, PolynomialApproximationDegree, 1, 1);
        var seed = SolveInterpolatingCurve(samples, sites, knots, PolynomialApproximationDegree, [start], [end],
            PolynomialApproximationDegree);
        var compact = seed.RemoveApproximationKnots(sites, new double[sites.Length], tolerance, startOrder: 1, endOrder: 1);
        if (FitsPolynomialCurve(compact, tolerance))
            return compact;
        if (!FitsPolynomialCurve(seed, tolerance))
            return null;
        compact = seed.RemoveApproximationKnots(sites, new double[sites.Length], .25 * tolerance, startOrder: 1, endOrder: 1);
        return FitsPolynomialCurve(compact, tolerance) ? compact : seed;
    }

    private double[] SamplePolynomialCurveSites(double tolerance)
    {
        var density = Math.Pow(tolerance, -.34);
        var sites = new List<double> { DomainStart };
        Span<Vector3d> derivatives = stackalloc Vector3d[2];
        for (var span = Degree; span < _controlPoints.Length; span++)
        {
            var lower = _knots[span];
            var upper = _knots[span + 1];
            if (lower == upper)
                continue;
            var unit = Extract(new(lower, upper)).Reparameterize(new(0, 1));
            var secondDerivative = 0d;
            for (var sample = 0; sample <= Degree; sample++)
            {
                unit.EvaluateDerivatives(sample / (double)Degree, derivatives);
                secondDerivative = Math.Max(secondDerivative, derivatives[1].Length);
            }
            var count = Math.Max(PolynomialApproximationDegree, Math.Ceiling(density *
                Math.Max(PolynomialApproximationDegree, Math.Sqrt(.125 * secondDerivative))));
            if (count > MaximumPolynomialFitSites - sites.Count)
                return [];
            var intervals = (int)count;
            var width = (upper - lower) / intervals;
            for (var i = 1; i < intervals; i++)
            {
                var parameter = lower + i * width;
                if (!(sites[^1] < parameter && parameter < upper))
                    return [];
                sites.Add(parameter);
            }
            sites.Add(upper);
        }
        return sites.ToArray();
    }

    private BSplineCurve FitPolynomialBySubdivision(double tolerance)
    {
        var knots = new List<double>();
        var points = new List<Point3d>();
        foreach (var span in GetBezierSpans())
            AppendHermiteFit(span, tolerance, knots, points);
        var result = FromControlNet(PolynomialApproximationDegree, CollectionsMarshal.AsSpan(points), CollectionsMarshal.AsSpan(knots), []);
        if (!FitsPolynomialCurve(result, tolerance))
            throw new ArithmeticException("The subdivided polynomial fit exceeds the requested deviation.");
        return result;
    }

    private static void AppendHermiteFit(BSplineCurve bezier, double tolerance, List<double> knots, List<Point3d> points)
    {
        var start = bezier.DomainStart;
        var end = bezier.DomainEnd;
        var unit = bezier.Reparameterize(new(0, 1));
        var cubic = CurveApproximation.FitBezierSpan(unit, new(0, 1)).Reparameterize(new(start, end));
        if (HaveMatchingBezierParameterizations(bezier, cubic, tolerance))
        {
            AppendPolynomialPieces(cubic, false, knots, points);
            return;
        }

        var middle = start + (end - start) * .5;
        if (!(start < middle && middle < end))
            throw new ArithmeticException("The polynomial approximation cannot be resolved further.");
        var (left, right) = bezier.Split(middle);
        AppendHermiteFit(left, tolerance, knots, points);
        AppendHermiteFit(right, tolerance, knots, points);
    }

    private bool FitsPolynomialCurve(BSplineCurve candidate, double tolerance)
    {
        var aligned = MakeCompatible([this, candidate], knotTolerance: 0);
        var domain = new ParameterInterval(DomainStart, DomainEnd);
        var reference = aligned[0].RefinePointQuerySpans(domain);
        var fit = aligned[1].RefinePointQuerySpans(domain);
        var degree = reference.Degree;
        for (var span = degree; span < reference._controlPoints.Length; span++)
        {
            if (reference._knots[span] == reference._knots[span + 1])
                continue;
            var first = span - degree;
            var length = degree + 1;
            if (!FitsBezierDifference(reference._controlPoints.AsSpan(first, length), fit._controlPoints.AsSpan(first, length),
                reference._weights.AsSpan(first, length), fit._weights.AsSpan(first, length), tolerance))
                return false;
        }
        return true;
    }

    private static void AppendPolynomialPieces(BSplineCurve piece, bool fullBreak, List<double> knots, List<Point3d> points)
    {
        if (points.Count == 0)
        {
            points.AddRange(piece.ControlPoints);
            knots.AddRange(piece.Knots);
            return;
        }
        if (!fullBreak)
            knots.RemoveAt(knots.Count - 1);
        points.AddRange(piece.ControlPoints[(fullBreak ? 0 : 1)..]);
        knots.AddRange(piece.Knots[(PolynomialApproximationDegree + 1)..]);
    }
}
