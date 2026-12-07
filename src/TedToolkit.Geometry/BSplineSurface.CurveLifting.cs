// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmSurface::LiftCurve and its isocurve and continuity helpers in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private const double LiftBreakTolerance = 1e-6;

    /// <summary>Lifts a UV spline into model space as a spatial B-spline.</summary>
    /// <param name="parameterCurve">The spline whose X and Y coordinates are U and V. Its Z coordinate is ignored.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for the approximation samples.</param>
    /// <param name="interval">The positive source parameter subinterval to lift, or null for the natural interval.</param>
    /// <param name="surfaceDomain">The UV rectangle within the surface's active domain, or null for the active domain.</param>
    /// <param name="skipContinuityChecks">Whether to fit without splits at low-continuity surface and UV curve knots.</param>
    /// <returns>The spatial spline and maximum sampled point-to-curve deviation during fitting.</returns>
    /// <remarks>
    /// UV coordinates are clamped to the supplied rectangle. A two-control linear isocurve uses an exact section
    /// of the surface, reversed as needed and mapped to the requested interval. Other traces are fitted by
    /// cubic Hermite spans. They interpolate positions at retained cuts and can differ between corresponding parameters.
    /// A recognized circular trace may use a rational arc, while the reported deviation comes from the Hermite samples.
    /// Very short or point-sized trace segments can be omitted, with remaining pieces joined in traversal order.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The parameter curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance, curve interval, or surface rectangle is invalid.</exception>
    /// <exception cref="ArithmeticException">The lift has no nondegenerate pieces, or the fit cannot be evaluated or joined.</exception>
    public (BSplineCurve Curve, double MaximumSampledDeviation) LiftCurve(BSplineCurve parameterCurve,
        double tolerance, ParameterInterval? interval = null, Bounds2d? surfaceDomain = null, bool skipContinuityChecks = false)
    {
        var range = SurfaceLiftTrace.ValidateInterval(parameterCurve, tolerance, interval);
        var bounds = ValidateActiveDomain(surfaceDomain, nameof(surfaceDomain));
        if (!(bounds.Width > 0 && bounds.Height > 0))
            throw new ArgumentOutOfRangeException(nameof(surfaceDomain));
        parameterCurve = ProjectToUvPlane(parameterCurve);
        if (TryLiftIsocurve(parameterCurve, range, bounds) is { } isocurve)
            return (isocurve, 0);

        var breaks = skipContinuityChecks ? [] : FindLiftCurveKnots(parameterCurve, range);
        var crossings = skipContinuityChecks ? [] : FindLiftSurfaceCrossings(parameterCurve, range);
        var trace = new SplineSurfaceLiftTrace(this, parameterCurve, bounds, crossings);
        return trace.Fit(range, tolerance, breaks, crossings.Keys);
    }

    internal static BSplineCurve ProjectToUvPlane(BSplineCurve curve)
    {
        foreach (var point in curve.ControlPoints)
            if (point.Z != 0)
            {
                var points = curve.ControlPoints.ToArray();
                for (var i = 0; i < points.Length; i++)
                    points[i] = new(points[i].X, points[i].Y, 0);
                return BSplineCurve.FromControlNet(curve.Degree, points, curve.Knots, curve.Weights);
            }
        return curve;
    }

    private BSplineCurve? TryLiftIsocurve(BSplineCurve parameterCurve, ParameterInterval interval, Bounds2d bounds)
    {
        if (parameterCurve.Degree != 1 || parameterCurve.ControlPoints.Length != 2)
            return null;
        var start = parameterCurve.Evaluate(interval.Min);
        var end = parameterCurve.Evaluate(interval.Max, SplineKnotSide.Left);
        var differenceU = Math.Abs(start.X - end.X);
        var differenceV = Math.Abs(start.Y - end.Y);
        var toleranceU = 1e-12 * (1 + bounds.Width);
        var toleranceV = 1e-12 * (1 + bounds.Height);
        BSplineCurve curve;
        bool reverse;
        if (differenceU < toleranceU && differenceV > toleranceV)
        {
            var trim = new ParameterInterval(Math.Clamp(start.Y, bounds.Min.Y, bounds.Max.Y),
                Math.Clamp(end.Y, bounds.Min.Y, bounds.Max.Y));
            if (!(trim.Length > 0))
                return null;
            curve = CreateIsoCurveAtU(Math.Clamp(start.X, bounds.Min.X, bounds.Max.X), trim);
            reverse = start.Y > end.Y;
        }
        else if (differenceV < toleranceV && differenceU > toleranceU)
        {
            var trim = new ParameterInterval(Math.Clamp(start.X, bounds.Min.X, bounds.Max.X),
                Math.Clamp(end.X, bounds.Min.X, bounds.Max.X));
            if (!(trim.Length > 0))
                return null;
            curve = CreateIsoCurveAtV(Math.Clamp(start.Y, bounds.Min.Y, bounds.Max.Y), trim);
            reverse = start.X > end.X;
        }
        else
            return null;
        if (reverse)
            curve = curve.Reverse();
        return curve.Reparameterize(interval);
    }

    private SortedDictionary<double, (double? U, double? V)> FindLiftSurfaceCrossings(
        BSplineCurve curve, ParameterInterval range)
    {
        var crossings = new SortedDictionary<double, (double? U, double? V)>();
        AddCrossings(alongU: true);
        AddCrossings(alongU: false);
        var result = new SortedDictionary<double, (double? U, double? V)>();
        var spacing = Math.Min(LiftBreakTolerance, range.Length / 1024);
        var previous = range.Min;
        foreach (var (parameter, coordinate) in crossings)
        {
            if (parameter - range.Min <= spacing || range.Max - parameter <= spacing)
                continue;
            if (parameter - previous <= spacing)
            {
                var old = result[previous];
                result[previous] = (old.U ?? coordinate.U, old.V ?? coordinate.V);
            }
            else
            {
                result.Add(parameter, coordinate);
                previous = parameter;
            }
        }
        return result;

        void AddCrossings(bool alongU)
        {
            var profile = GetContinuityProfile(alongU).Knots;
            foreach (var knot in profile.AsSpan(1, profile.Length - 2))
            {
                if (knot.Level >= SurfaceContinuityLevel.C1)
                    continue;
                var plane = alongU ? new Plane3d(new(knot.Parameter, 0, 0), new(1, 0, 0)) :
                    new Plane3d(new(0, knot.Parameter, 0), new(0, 1, 0));
                foreach (var contact in curve.IntersectPlane(plane, range))
                {
                    AddCrossing(contact.Parameters.Min, knot.Parameter, alongU);
                    AddCrossing(contact.Parameters.Max, knot.Parameter, alongU);
                }
            }
        }

        void AddCrossing(double parameter, double knot, bool alongU)
        {
            crossings.TryGetValue(parameter, out var value);
            crossings[parameter] = alongU ? (knot, value.V) : (value.U, knot);
        }
    }

    internal static double[] FindLiftCurveKnots(BSplineCurve curve, ParameterInterval range)
    {
        var result = new List<double>();
        var knots = curve.Knots;
        for (var i = curve.Degree + 1; i < knots.Length - curve.Degree - 1;)
        {
            var parameter = knots[i];
            var end = i + 1;
            while (knots[end] == parameter)
                end++;
            if (range.Min < parameter && parameter < range.Max && end - i >= curve.Degree &&
                CurveContinuity.Evaluate(curve, parameter).Parametric < CurveContinuityOrder.First)
                result.Add(parameter);
            i = end;
        }
        return result.ToArray();
    }
}
