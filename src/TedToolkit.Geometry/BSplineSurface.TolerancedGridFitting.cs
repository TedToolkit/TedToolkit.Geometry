// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_FitSrfApproxTol and the rectangular route of SmBSplineSurface::ApproximatePoints in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Selects knots for higher-degree least-squares fits of a sampled surface.</summary>
public enum SurfaceGridKnotStrategy
{
    /// <summary>Uses the surviving knots from the last fit with the multiplicities appropriate to the new degree.</summary>
    ReuseReducedKnots,

    /// <summary>Clusters the current sample parameters to compute new knots.</summary>
    ClusterSampleParameters,
}

public sealed partial class BSplineSurface
{
    /// <summary>Fits a rectangular sample grid by reducing knots and refitting through increasing degrees.</summary>
    /// <param name="points">Finite grid samples with V varying fastest.</param>
    /// <param name="countU">The number of U samples.</param>
    /// <param name="countV">The number of V samples.</param>
    /// <param name="degreeU">The final U degree, less than the U sample count.</param>
    /// <param name="degreeV">The final V degree, less than the V sample count.</param>
    /// <param name="tolerance">The finite, nonnegative model-space sample error budget.</param>
    /// <param name="knotStrategy">How knot vectors are chosen when increasing degree.</param>
    /// <param name="initialDegreeU">The positive starting U degree, at most the final U degree.</param>
    /// <param name="initialDegreeV">The positive starting V degree, at most the final V degree.</param>
    /// <param name="preserveKnotContinuity">Increases the multiplicity of surviving interior knots as their degree increases.</param>
    /// <returns>A clamped polynomial surface of the requested final degrees on the unit square.</returns>
    /// <remarks>
    /// The algorithm starts from chord-length site arrays. A higher-degree fit must pass the interior sample
    /// distance check from locally adjusted sites. Knot reduction checks accumulated bounds at the sample sites.
    /// If degree progression fails, interpolation restarts at a higher degree. The multiplicity option affects
    /// only reused knots.
    /// </remarks>
    /// <exception cref="ArgumentException">The sample grid or an option is invalid.</exception>
    /// <exception cref="ArithmeticException">The interpolation or a reduced control net cannot be represented.</exception>
    public static BSplineSurface ApproximateGridToTolerance(ReadOnlySpan<Point3d> points, int countU, int countV,
        int degreeU, int degreeV, double tolerance, SurfaceGridKnotStrategy knotStrategy = SurfaceGridKnotStrategy.ReuseReducedKnots,
        int initialDegreeU = 2, int initialDegreeV = 2, bool preserveKnotContinuity = false)
    {
        ValidateSampleGrid(points, countU, countV, countU, countV, degreeU, degreeV);
        ValidateDeviationTolerance(tolerance);
        if (initialDegreeU < 1 || initialDegreeU > degreeU)
            throw new ArgumentOutOfRangeException(nameof(initialDegreeU));
        if (initialDegreeV < 1 || initialDegreeV > degreeV)
            throw new ArgumentOutOfRangeException(nameof(initialDegreeV));
        if (knotStrategy is not (SurfaceGridKnotStrategy.ReuseReducedKnots or SurfaceGridKnotStrategy.ClusterSampleParameters))
            throw new ArgumentOutOfRangeException(nameof(knotStrategy));

        var (originalU, originalV) = GetGridParameters(points, countU, countV, SplineInterpolationParameterization.ChordLength);
        var bounds = Bounds3d.Empty;
        foreach (var point in points)
            bounds = bounds.Include(point);
        var coincidenceTolerance = bounds.Max.OffsetFrom(bounds.Min).Length * 1e-4;
        var u = new double[countU];
        var v = new double[countV];
        var errors = new double[points.Length];
        var reuseCountU = 0;
        var reuseCountV = 0;
        int seedDegreeU = initialDegreeU, seedDegreeV = initialDegreeV;
        while (true)
        {
            originalU.CopyTo(u, 0);
            originalV.CopyTo(v, 0);
            Array.Clear(errors);
            var fit = FitGrid(points, u, v, countU, countV, seedDegreeU, seedDegreeV, leastSquares: false);
            while (true)
            {
                fit = fit.RemoveGridApproximationKnots(u, v, errors, tolerance);
                if (fit.DegreeU == degreeU && fit.DegreeV == degreeV)
                    return fit;
                var nextU = Math.Min(fit.DegreeU + 1, degreeU);
                var nextV = Math.Min(fit.DegreeV + 1, degreeV);

                try
                {
                    double[] knotsU;
                    double[] knotsV;
                    if (knotStrategy == SurfaceGridKnotStrategy.ReuseReducedKnots)
                    {
                        knotsU = RaiseFittingKnots(fit._knotsU, fit.DegreeU, nextU, preserveKnotContinuity);
                        var newCountU = knotsU.Length - nextU - 1;
                        if (nextU > fit.DegreeU)
                            reuseCountU = newCountU;
                        if (newCountU > countU)
                            break;
                        knotsV = RaiseFittingKnots(fit._knotsV, fit.DegreeV, nextV, preserveKnotContinuity);
                        var newCountV = knotsV.Length - nextV - 1;
                        if (nextV > fit.DegreeV)
                            reuseCountV = newCountV;
                        // A fixed-degree axis retains the previous least-squares size in NLib.
                        // Restart if removal changed that size and the old buffer no longer describes a valid basis.
                        if (reuseCountU != newCountU || reuseCountV != newCountV)
                            break;
                    }
                    else
                    {
                        knotsU = BSplineCurve.ApproximationKnots(u, Math.Min(fit.ControlPointCountU + 1, countU), nextU);
                        knotsV = BSplineCurve.ApproximationKnots(v, Math.Min(fit.ControlPointCountV + 1, countV), nextV);
                    }
                    var controlsU = knotsU.Length - nextU - 1;
                    var controlsV = knotsV.Length - nextV - 1;
                    if (controlsU > countU || controlsV > countV)
                        break;
                    fit = FitGrid(points, u, v, controlsU, controlsV, nextU, nextV, leastSquares: true, knotsU, knotsV);
                    if (!fit.TryAdjustGridParameters(points, u, v, errors, coincidenceTolerance, tolerance))
                        break;
                }
                catch (ArithmeticException)
                {
                    // Retry from an interpolant at the next seed degree when the reduced basis has no usable fit.
                    break;
                }
            }
            seedDegreeU = Math.Min(seedDegreeU + 1, degreeU);
            seedDegreeV = Math.Min(seedDegreeV + 1, degreeV);
        }
    }

    private static double[] RaiseFittingKnots(double[] knots, int degree, int nextDegree, bool preserveContinuity)
    {
        if (degree == nextDegree)
            return knots;
        var interior = knots.AsSpan(degree + 1, knots.Length - 2 * (degree + 1));
        var raised = new List<double>(knots.Length + 2);
        for (var i = 0; i <= nextDegree; i++)
            raised.Add(knots[0]);
        var previous = knots[0];
        foreach (var knot in interior)
        {
            if (preserveContinuity && knot != previous)
                raised.Add(knot);
            raised.Add(knot);
            previous = knot;
        }
        for (var i = 0; i <= nextDegree; i++)
            raised.Add(knots[^1]);
        return raised.ToArray();
    }

    private bool TryAdjustGridParameters(ReadOnlySpan<Point3d> points, double[] u, double[] v,
        double[] errors, double coincidenceTolerance, double tolerance)
    {
        var closedU = FittingControlNetIsClosed(alongU: true);
        var closedV = FittingControlNetIsClosed(alongU: false);
        for (var i = 1; i < u.Length - 1; i++)
            for (var j = 1; j < v.Length - 1; j++)
            {
                var index = i * v.Length + j;
                if (!TryProjectGridSample(points[index], u[i], v[j], closedU, closedV, coincidenceTolerance,
                    out var parameters, out var distance) || distance > tolerance)
                    return false;
                u[i] = parameters.X;
                v[j] = parameters.Y;
                errors[index] = distance;
            }
        return true;
    }

    private bool FittingControlNetIsClosed(bool alongU)
    {
        var first = alongU ? ControlPointCountV : ControlPointCountU;
        var stride = alongU ? 1 : ControlPointCountV;
        var lastOffset = alongU ? (ControlPointCountU - 1) * ControlPointCountV : ControlPointCountV - 1;
        for (var i = 0; i < first; i++)
            if (_controlPoints[lastOffset + i * stride].OffsetFrom(_controlPoints[i * stride]).Length > 1e-7)
                return false;
        return true;
    }

    private bool TryProjectGridSample(Point3d point, double u, double v, bool closedU, bool closedV,
        double coincidenceTolerance, out Point2d closest, out double bestDistance)
    {
        closest = default;
        bestDistance = double.PositiveInfinity;
        var oversizedU = 0;
        var oversizedV = 0;
        for (var iteration = 0; iteration < 50; iteration++)
        {
            var jet = EvaluateJet(u, v, SplineKnotSide.Left, SplineKnotSide.Left);
            var gap = jet.Position.OffsetFrom(point);
            var distance = FittingMagnitude(gap);
            if (distance < bestDistance)
            {
                closest = new(u, v);
                bestDistance = distance;
            }
            if (distance <= coincidenceTolerance)
                return true;
            var speedU = FittingMagnitude(jet.DerivativeU);
            var speedV = FittingMagnitude(jet.DerivativeV);
            if (!(speedU > 0 && speedV > 0 && double.IsFinite(speedU) && double.IsFinite(speedV)))
                return false;
            var inverseU = 1 / speedU;
            var inverseV = 1 / speedV;
            var tangentU = jet.DerivativeU.Scale(inverseU);
            var tangentV = jet.DerivativeV.Scale(inverseV);
            var f = gap.Dot(tangentU);
            var g = gap.Dot(tangentV);
            if (distance == bestDistance && Math.Abs(f) / (speedU * distance) <= 1e-6 &&
                Math.Abs(g) / (speedV * distance) <= 1e-6)
                return true;

            // Use unit tangent derivatives and limit adverse second-derivative contributions to each diagonal.
            var diagonalU = jet.DerivativeU.Dot(tangentU);
            var diagonalV = jet.DerivativeV.Dot(tangentV);
            var fu = diagonalU + Math.Max(-.5 * diagonalU, gap.Dot(UnitTangentDerivative(tangentU, jet.DerivativeUU, inverseU)));
            var gv = diagonalV + Math.Max(-.5 * diagonalV, gap.Dot(UnitTangentDerivative(tangentV, jet.DerivativeVV, inverseV)));
            var fv = jet.DerivativeV.Dot(tangentU) + gap.Dot(UnitTangentDerivative(tangentU, jet.DerivativeUV, inverseU));
            var gu = jet.DerivativeU.Dot(tangentV) + gap.Dot(UnitTangentDerivative(tangentV, jet.DerivativeUV, inverseV));
            var determinant = fu * gv - fv * gu;
            var nextU = u - (f * gv - fv * g) / determinant;
            var nextV = v - (fu * g - f * gu) / determinant;
            if (!double.IsFinite(nextU) || !double.IsFinite(nextV))
                return false;
            var outsideU = nextU < 0 || nextU > 1;
            var outsideV = nextV < 0 || nextV > 1;
            nextU = BoundGridFitParameter(nextU, u, closedU, ref oversizedU);
            nextV = BoundGridFitParameter(nextV, v, closedV, ref oversizedV);
            if (oversizedU > 2 || oversizedV > 2)
                return false;

            var edgeU = outsideV && !closedV ? u - f / fu : double.NaN;
            var edgeV = outsideU && !closedU ? v - g / gv : double.NaN;
            var alternateU = edgeU >= 0 && edgeU <= 1;
            var alternateV = edgeV >= 0 && edgeV <= 1;
            if (alternateU || alternateV)
            {
                var candidateU = alternateU ? edgeU : nextU;
                var candidateV = alternateV ? edgeV : nextV;
                var trial = EvaluateDerivatives(candidateU, candidateV, 0, [], SplineKnotSide.Left, SplineKnotSide.Left);
                var proposed = EvaluateDerivatives(nextU, nextV, 0, [], SplineKnotSide.Left, SplineKnotSide.Left);
                if (trial.OffsetFrom(point).LengthSquared < proposed.OffsetFrom(point).LengthSquared)
                    (nextU, nextV) = (candidateU, candidateV);
            }
            var step = jet.DerivativeU.Scale(nextU - u).Add(jet.DerivativeV.Scale(nextV - v));
            if (FittingMagnitude(step) <= coincidenceTolerance && distance == bestDistance)
                return true;
            (u, v) = (nextU, nextV);
        }
        return false;
    }

    private static Vector3d UnitTangentDerivative(Vector3d unit, Vector3d derivative, double inverseSpeed) =>
        derivative.Subtract(unit.Scale(unit.Dot(derivative))).Scale(inverseSpeed);

    private static double FittingMagnitude(Vector3d vector)
    {
        var squared = vector.LengthSquared;
        return double.IsNormal(squared) ? Math.Sqrt(squared) : vector.Length;
    }

    private static double BoundGridFitParameter(double parameter, double previous, bool closed, ref int oversized)
    {
        if (!closed)
            return Math.Clamp(parameter, 0, 1);
        if (parameter <= -100 || parameter >= 101)
        {
            oversized++;
            return previous;
        }
        oversized = 0;
        while (parameter < 0)
            parameter++;
        while (parameter > 1)
            parameter--;
        return parameter;
    }
}
