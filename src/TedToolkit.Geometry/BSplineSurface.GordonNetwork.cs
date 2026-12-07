// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the curve network preparation in SmBSplineSurface::PrepCurvesForSurfacing
// and the linear path of N_ReparmCrvsIsectPt in USD BRep v1.0.2.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Aligns the crossings of two spline curve families and builds a polynomial Gordon surface.</summary>
    /// <param name="curvesAlongU">Continuous U-directed curves in increasing V order.</param>
    /// <param name="curvesAlongV">Continuous V-directed curves in increasing U order.</param>
    /// <param name="intersectionTolerance">The model-space crossing tolerance. Null computes it from the central curves' lengths.</param>
    /// <returns>A surface on the unit square fitted through the aligned curve network.</returns>
    /// <remarks>
    /// Crossings are found on the original curves. Rational curves are approximated with cubic
    /// polynomial curves using a tolerance of one millionth of the mean sampled central-curve length.
    /// The curves are reparameterized piecewise linearly so the crossings in one direction share
    /// the same sites. The outer curves bound the fitted portion of the network.
    /// At most one family can close across the seam.
    /// </remarks>
    /// <exception cref="ArgumentException">The curve families or crossing order are invalid, or a required crossing is missing.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The requested tolerance is negative or nonfinite.</exception>
    /// <exception cref="ArithmeticException">A crossing or aligned control net cannot be represented.</exception>
    public static BSplineSurface CreateGordonSurface(ReadOnlySpan<BSplineCurve> curvesAlongU,
        ReadOnlySpan<BSplineCurve> curvesAlongV, double? intersectionTolerance = null)
    {
        ValidateSurfaceNetworkFamily(curvesAlongU, nameof(curvesAlongU));
        ValidateSurfaceNetworkFamily(curvesAlongV, nameof(curvesAlongV));
        if ((long)curvesAlongU.Length * curvesAlongV.Length > Array.MaxLength)
            throw new ArgumentException("The curve network has too many crossings.");
        if (intersectionTolerance is double value && (!(value >= 0) || !double.IsFinite(value)))
            throw new ArgumentOutOfRangeException(nameof(intersectionTolerance));

        var closureTolerance = DefaultSurfaceNetworkTolerance(curvesAlongU, curvesAlongV);
        var tolerance = intersectionTolerance ?? 100 * closureTolerance;
        var (alignedU, alignedV, sitesU, sitesV) = PreparePolynomialSurfaceNetwork(curvesAlongU, curvesAlongV,
            closureTolerance, tolerance, intermediateRailControls: 0);
        return CreateGordonSurface(alignedU, alignedV, sitesU, sitesV);
    }

    private static double DefaultSurfaceNetworkTolerance(ReadOnlySpan<BSplineCurve> curvesAlongU,
        ReadOnlySpan<BSplineCurve> curvesAlongV) =>
        1e-6 * (.5 * curvesAlongU[curvesAlongU.Length / 2].ApproximateLength() +
            .5 * curvesAlongV[curvesAlongV.Length / 2].ApproximateLength());

    private static (BSplineCurve[] AlongU, BSplineCurve[] AlongV, double[] SitesU, double[] SitesV)
        PreparePolynomialSurfaceNetwork(ReadOnlySpan<BSplineCurve> curvesAlongU, ReadOnlySpan<BSplineCurve> curvesAlongV,
            double closureTolerance, double tolerance, int intermediateRailControls)
    {
        if (!double.IsFinite(tolerance) || !double.IsFinite(closureTolerance))
            throw new ArithmeticException("The network scale exceeds the finite range.");
        var closedU = IsClosedNetworkCurve(curvesAlongU[0], closureTolerance);
        var closedV = IsClosedNetworkCurve(curvesAlongV[0], closureTolerance);
        if (closedU && closedV)
            throw new ArgumentException("At most one family can close across the network seam.");
        var seam = closedU ? SurfaceParameterAxis.U : closedV ? SurfaceParameterAxis.V : (SurfaceParameterAxis?)null;

        var sourceU = new double[curvesAlongU.Length][];
        var sourceV = new double[curvesAlongV.Length][];
        for (var i = 0; i < sourceU.Length; i++)
            sourceU[i] = new double[sourceV.Length];
        for (var j = 0; j < sourceV.Length; j++)
            sourceV[j] = new double[sourceU.Length];
        for (var i = 0; i < sourceU.Length; i++)
            for (var j = 0; j < sourceV.Length; j++)
            {
                var fraction = ((double)j / (sourceV.Length - 1), (double)i / (sourceU.Length - 1));
                var crossing = FindSurfaceNetworkCrossing(curvesAlongU[i], curvesAlongV[j], tolerance, seam, fraction);
                (sourceU[i][j], sourceV[j][i]) = crossing ??
                    throw new ArgumentException($"The network curves at ({i}, {j}) need an isolated crossing within tolerance.");
            }

        var (alignedU, sitesU) = AlignSurfaceNetworkFamily(curvesAlongU, sourceU, closureTolerance, intermediateRailControls);
        var (alignedV, sitesV) = AlignSurfaceNetworkFamily(curvesAlongV, sourceV, closureTolerance, 0);
        return (alignedU, alignedV, sitesU, sitesV);
    }

    private static void ValidateSurfaceNetworkFamily(ReadOnlySpan<BSplineCurve> curves, string name)
    {
        if (curves.Length < 2)
            throw new ArgumentException("At least two curves are required in each direction.", name);
        foreach (var curve in curves)
        {
            if (curve is null)
                throw new ArgumentException("The curve network requires non-null splines.", name);
            for (var i = curve.Degree + 1; i + curve.Degree < curve.ControlPoints.Length; i++)
                if (curve.Knots[i] == curve.Knots[i + curve.Degree])
                    throw new ArgumentException("A network curve cannot have a full interior knot break.", name);
        }
    }

    private static bool IsClosedNetworkCurve(BSplineCurve curve, double tolerance) =>
        !IsCollapsedNetworkCurve(curve) &&
        curve.Evaluate(curve.DomainStart).OffsetFrom(curve.Evaluate(curve.DomainEnd)).Length <= tolerance;

    private static bool IsCollapsedNetworkCurve(BSplineCurve curve)
    {
        var points = curve.ControlPoints;
        foreach (var point in points[1..])
            if (point != points[0])
                return false;
        return true;
    }

    private static (double U, double V)? FindSurfaceNetworkCrossing(BSplineCurve curveU, BSplineCurve curveV, double tolerance,
        SurfaceParameterAxis? seam, (double U, double V) fraction)
    {
        var collapsedU = IsCollapsedNetworkCurve(curveU);
        var collapsedV = IsCollapsedNetworkCurve(curveV);
        var startU = curveU.DomainStart;
        var startV = curveV.DomainStart;
        var proratedU = double.Lerp(startU, curveU.DomainEnd, fraction.U);
        var proratedV = double.Lerp(startV, curveV.DomainEnd, fraction.V);
        if (collapsedU && collapsedV)
        {
            if (curveU.ControlPoints[0].OffsetFrom(curveV.ControlPoints[0]).Length <= tolerance)
                return (proratedU, proratedV);
        }
        else if (collapsedU)
        {
            var drop = curveV.DropPoint(curveU.ControlPoints[0], new(CurvePointQuery.Intersect, tolerance)).Solution;
            if (drop is { } hit)
                return (proratedU, hit.Parameters.Min);
        }
        else if (collapsedV)
        {
            var drop = curveU.DropPoint(curveV.ControlPoints[0], new(CurvePointQuery.Intersect, tolerance)).Solution;
            if (drop is { } hit)
                return (hit.Parameters.Min, proratedV);
        }
        else if (!ReferenceEquals(curveU, curveV))
        {
            var hits = curveU.IntersectCurve(curveV, tolerance).Points;
            if (hits.Length == 2 && seam == SurfaceParameterAxis.U)
            {
                var best = hits[fraction.U == 0 ? 0 : 1];
                return (best.FirstParameter, best.SecondParameter);
            }
            if (hits.Length == 2 && seam == SurfaceParameterAxis.V)
            {
                var best = (hits[0].SecondParameter < hits[1].SecondParameter) == (fraction.V == 0) ? hits[0] : hits[1];
                return (best.FirstParameter, best.SecondParameter);
            }
            if (hits.Length != 0)
            {
                var best = hits[0];
                foreach (var candidate in hits.AsSpan(1))
                    if (candidate.Distance < best.Distance)
                        best = candidate;
                return (best.FirstParameter, best.SecondParameter);
            }
        }
        return null;
    }

    private static (BSplineCurve[] Curves, double[] Sites) AlignSurfaceNetworkFamily(ReadOnlySpan<BSplineCurve> curves,
        double[][] crossings, double approximationTolerance, int intermediateControls)
    {
        var common = new double[crossings[0].Length];
        common[^1] = 1;
        foreach (var line in crossings)
        {
            ValidateGridParameters(line, nameof(crossings));
            var start = line[0];
            var width = line[^1] - start;
            for (var i = 1; i < line.Length - 1; i++)
                common[i] += (line[i] - start) / width;
        }
        for (var i = 1; i < common.Length - 1; i++)
            common[i] /= curves.Length;
        ValidateGridParameters(common, nameof(crossings));

        var unitCurves = new BSplineCurve[curves.Length];
        for (var i = 0; i < curves.Length; i++)
        {
            var curve = curves[i];
            if (!curve.Weights.IsEmpty)
                curve = curve.ApproximateAsPolynomial(Math.Max(approximationTolerance, double.Epsilon));
            unitCurves[i] = curve.Reparameterize(new(0, 1));
            var width = curve.DomainEnd - curve.DomainStart;
            for (var j = 0; j < crossings[i].Length; j++)
                crossings[i][j] = (crossings[i][j] - curve.DomainStart) / width;
        }
        var compatible = BSplineCurve.MakeCompatible(unitCurves, knotTolerance: 1e-8);
        var refine = compatible[0].ControlPoints.Length - 1 < (long)common.Length * intermediateControls;
        for (var i = 0; i < compatible.Length; i++)
        {
            if (refine)
                compatible[i] = InsertSweepIntervalKnots(compatible[i], crossings[i], intermediateControls);
            compatible[i] = MapSurfaceNetworkCurve(compatible[i], crossings[i], common);
        }
        return (BSplineCurve.MakeCompatible(compatible, knotTolerance: 1e-8), common);
    }

    private static BSplineCurve InsertSweepIntervalKnots(BSplineCurve curve, double[] crossings, int intermediateControls)
    {
        var knots = new List<double>();
        for (var i = 1; i < crossings.Length; i++)
        {
            var step = (crossings[i] - crossings[i - 1]) / (intermediateControls + 1d);
            if (step <= 1e-6)
                continue;
            for (var j = 1; j <= intermediateControls; j++)
            {
                var parameter = crossings[i - 1] + j * step;
                var span = SplineBasis.FindSpan(curve.Knots, curve.Degree, parameter);
                if (SplineKnots.CountCopiesEndingAt(curve.Knots, parameter, span) < curve.Degree)
                    knots.Add(parameter);
            }
        }
        return curve.InsertKnots(CollectionsMarshal.AsSpan(knots));
    }

    private static BSplineCurve MapSurfaceNetworkCurve(BSplineCurve curve, double[] source, double[] target)
    {
        var knots = new List<double>();
        var controls = new List<Point3d>();
        for (var i = 1; i < source.Length; i++)
        {
            var segment = curve.Extract(new(source[i - 1], source[i])).Reparameterize(new(target[i - 1], target[i]));
            if (i != 1)
            {
                // Preserve the vertex once and retain degree copies of the shared knot.
                knots.RemoveAt(knots.Count - 1);
                knots.AddRange(segment.Knots[(curve.Degree + 1)..]);
                controls.AddRange(segment.ControlPoints[1..]);
            }
            else
            {
                knots.AddRange(segment.Knots);
                controls.AddRange(segment.ControlPoints);
            }
        }
        return new(curve.Degree, CollectionsMarshal.AsSpan(controls), CollectionsMarshal.AsSpan(knots));
    }
}
