// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts limit_inner_cross_derivs and limit_cross_deriv in nurbs/srf_adv/p6.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private static void LimitPatchFanFields(CoonsBoundary[] forward, CoonsBoundary[] backward, PatchFanSpoke[] spokes)
    {
        for (var i = 0; i < spokes.Length; i++)
        {
            var previous = PreviousPatchFanSide(i, spokes.Length);
            var bottom = forward[i];
            var left = backward[previous];
            var top = spokes[previous];
            var right = spokes[i];
            var uWidth = bottom.Curve.DomainEnd - bottom.Curve.DomainStart;
            var vWidth = left.Curve.DomainEnd - left.Curve.DomainStart;
            spokes[previous] = top with { LeftField = LimitRadialField(bottom, top.Curve, top.LeftField, vWidth) };
            spokes[i] = right with { RightField = LimitRadialField(left, right.Curve, right.RightField, uWidth) };
        }
    }

    private static BSplineCurve LimitRadialField(CoonsBoundary opposite, BSplineCurve radial, BSplineCurve derivative, double width)
    {
        var count = radial.ControlPoints.Length;
        if (count < 5 || opposite.Curve.ControlPoints.Length != count ||
            opposite.CrossDerivative.ControlPoints.Length != count || derivative.ControlPoints.Length != count || !(width > 0))
            return derivative;

        var scale = 1d;
        for (var i = 1; i < count - 1; i++)
        {
            var parameter = radial.GetGrevilleAbscissa(i);
            var jet = opposite.Curve.EvaluateJet(parameter, SplineKnotSide.Left);
            var across = opposite.CrossDerivative.Evaluate(parameter, SplineKnotSide.Left).OffsetFrom(default);
            if (!jet.FirstDerivative.Cross(across).TryNormalizeDirection(out var normal))
                continue;
            var height = radial.Evaluate(parameter, SplineKnotSide.Left).OffsetFrom(jet.Position).Dot(normal);
            var inclination = derivative.ControlPoints[i].OffsetFrom(default).Dot(normal);
            var innerHeight = height - (width / 3) * inclination;
            if (height > 0 && innerHeight < 0 || height < 0 && innerHeight > 0)
                scale = Math.Min(scale, 3 * height / (width * inclination));
        }
        if (!(scale < 1))
            return derivative;

        // Keep the four endpoint controls and twists that adjacent patches share.
        var controls = derivative.ControlPoints.ToArray();
        for (var i = 2; i < controls.Length - 2; i++)
            controls[i] = controls[i].OffsetFrom(default).Scale(scale).AsPoint();
        return new(derivative.Degree, controls, derivative.Knots);
    }
}
