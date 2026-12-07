// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the primitive evaluation in solidcore/src/eval/curve.rs.

namespace TedToolkit.Geometry;

internal static class CurveParameterEvaluation
{
    internal static CurveDerivatives3d ReadFirst(ICurve3d curve, double parameter)
    {
        var side = SplineKnotSide.Right;
        if (curve is BSplineCurve spline)
        {
            var (point, derivative) = spline.EvaluateExtrapolatedWithDerivative(parameter, side);
            return new(point, derivative, default);
        }
        if (curve is HomogeneousBSplineCurve homogeneous)
        {
            Span<Vector3d> derivative = stackalloc Vector3d[1];
            var point = homogeneous.EvaluateDerivatives(parameter, derivative, side, extrapolate: true);
            return new(point, derivative[0], default);
        }
        if (curve is Polyline3d polyline)
            return polyline.EvaluateJet(Math.Clamp(parameter, 0, polyline.DomainEnd), side);
        return curve.EvaluateJet(parameter, side);
    }

    internal static bool TryReadSecond(ICurve3d curve, double parameter, out CurveDerivatives3d jet)
    {
        if (curve is not (BSplineCurve or HomogeneousBSplineCurve))
        {
            jet = ReadFirst(curve, parameter);
            return true;
        }
        jet = default;
        var start = curve.DomainStart;
        var end = curve.DomainEnd;
        var slack = 1e-9 * Math.Max(1, Math.Max(end - start, Math.Max(Math.Abs(start), Math.Abs(end))));
        if (parameter < start - slack || parameter > end + slack)
            return false;
        var t = Math.Clamp(parameter, start, end);
        Span<Vector3d> derivatives = stackalloc Vector3d[2];
        var point = curve is BSplineCurve spline
            ? spline.EvaluateDerivatives(t, derivatives)
            : ((HomogeneousBSplineCurve)curve).EvaluateDerivatives(t, derivatives);
        jet = new(point, derivatives[0], derivatives[1]);
        return true;
    }
}
