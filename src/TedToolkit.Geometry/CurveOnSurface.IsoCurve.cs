// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the exact UV-line path in SolidCore's topology/brep/p5.rs::exact_bspline_of_edge.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class CurveOnSurface
{
    /// <summary>Extracts a spatial spline over one affine UV span with one constant coordinate.</summary>
    /// <param name="interval">A positive interval within the trace's domain.</param>
    /// <param name="curve">The exact section in the trace's original parameters, including its traversal direction.</param>
    /// <returns>True when the section lies inside the modeled rectangle and has a representable spline form.</returns>
    public bool TryExtractExactIsoparametricCurve(ParameterInterval interval, [NotNullWhen(true)] out BSplineCurve? curve)
    {
        curve = null;
        if (ParameterCurve.Degree != 1 || !(DomainStart <= interval.Min && interval.Min < interval.Max && interval.Max <= DomainEnd))
            return false;
        var span = SplineBasis.FindSpan(ParameterCurve.Knots, 1, interval.Min, SplineKnotSide.Right);
        if (span != SplineBasis.FindSpan(ParameterCurve.Knots, 1, interval.Max, SplineKnotSide.Left) ||
            !ParameterCurve.Weights.IsEmpty && ParameterCurve.Weights[span - 1] != ParameterCurve.Weights[span])
            return false;
        var first = ParameterCurve.ControlPoints[span - 1];
        var last = ParameterCurve.ControlPoints[span];
        var fixedU = first.X == last.X && first.Y != last.Y;
        var fixedV = first.Y == last.Y && first.X != last.X;
        if (!fixedU && !fixedV)
            return false;

        try
        {
            var a = EvaluateUv(interval.Min);
            var b = EvaluateUv(interval.Max, SplineKnotSide.Left);
            var bounds = _useStoredUv ? Surface.ActiveSurfaceBounds : SurfaceDomain;
            if (!bounds.Contains(a) || !bounds.Contains(b) ||
                (_continueEndSpans && (!Surface.ActiveSurfaceBounds.Contains(a) || !Surface.ActiveSurfaceBounds.Contains(b))))
                return false;

            var from = fixedU ? a.Y : a.X;
            var to = fixedU ? b.Y : b.X;
            if (from == to)
                return false;

            var varying = new ParameterInterval(from, to);
            var section = fixedU ? Surface.CreateIsoCurveAtU(first.X, varying) : Surface.CreateIsoCurveAtV(first.Y, varying);
            curve = (from > to ? section.Reverse() : section).Reparameterize(interval);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }
}
