// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the four-dimensional Hermite Coons rule from SolidCore's blend_corner/mixed/algebra.rs.

namespace TedToolkit.Geometry;

/// <summary>A homogeneous boundary and its transverse first-partial field.</summary>
/// <param name="Curve">The homogeneous position curve in increasing parameter order.</param>
/// <param name="CrossDerivative">
/// The field of derivatives of the weighted position and weight in the increasing transverse direction.
/// Its parameter runs along the boundary. Its weight components may be signed or zero.
/// </param>
public readonly record struct HomogeneousCoonsBoundary(
    HomogeneousBSplineCurve Curve, HomogeneousBSplineCurve CrossDerivative)
{
    /// <summary>Builds a transverse field from three homogeneous curves and cubic Hermite coefficients.</summary>
    /// <param name="curve">The homogeneous position curve on [0, 1].</param>
    /// <param name="direction">The homogeneous transverse direction curve on [0, 1].</param>
    /// <param name="start">Coefficients and their first derivatives at parameter zero.</param>
    /// <param name="end">Coefficients and their first derivatives at parameter one.</param>
    /// <param name="tangent">An alternate homogeneous tangent field on [0, 1]. Null uses the derivative of the position curve.</param>
    /// <returns>The boundary and the resulting homogeneous transverse field.</returns>
    /// <exception cref="ArgumentException">A domain or coefficient is invalid, or the resulting field is discontinuous.</exception>
    /// <exception cref="ArithmeticException">The resulting field has unrepresentable controls.</exception>
    public static HomogeneousCoonsBoundary FromHermiteRibbon(HomogeneousBSplineCurve curve,
        HomogeneousBSplineCurve direction, CoonsRibbonEndpoint start, CoonsRibbonEndpoint end,
        HomogeneousBSplineCurve? tangent = null) =>
        new(curve, HomogeneousBSplineCurve.BuildCoonsRibbon(curve, direction, start, end, tangent));
}

/// <summary>The three scalar Hermite functions and their rates at a Coons boundary endpoint.</summary>
/// <param name="Coefficients">The coefficients of the position, tangent, and transverse direction, in that order.</param>
/// <param name="Derivatives">The three coefficient derivatives with respect to the boundary parameter.</param>
public readonly record struct CoonsRibbonEndpoint(Vector3d Coefficients, Vector3d Derivatives);

public sealed partial class BSplineSurface
{
    /// <summary>Creates a rational Coons patch by interpolating homogeneous boundary positions and partials.</summary>
    /// <param name="uAtMinimumV">The increasing-U boundary and its V partial at V = 0.</param>
    /// <param name="uAtMaximumV">The increasing-U boundary and its V partial at V = 1.</param>
    /// <param name="vAtMinimumU">The increasing-V boundary and its U partial at U = 0.</param>
    /// <param name="vAtMaximumU">The increasing-V boundary and its U partial at U = 1.</param>
    /// <returns>A positive-weight NURBS surface on [0, 1] in each axis.</returns>
    /// <remarks>
    /// Supply continuous splines on [0, 1] in a common homogeneous scale. Exact boundary
    /// interpolation requires the supplied corner positions and partials to agree. The corner
    /// interpolant takes positions, U partials, and twists from the U-running sides and V
    /// partials from the V-running sides. It uses the supplied data directly.
    /// </remarks>
    /// <exception cref="ArgumentException">A curve or field is missing, has a break, or has a domain other than [0, 1].</exception>
    /// <exception cref="ArithmeticException">The blended controls cannot be represented with finite coordinates and positive weights.</exception>
    public static BSplineSurface CreateRationalCoonsPatch(HomogeneousCoonsBoundary uAtMinimumV,
        HomogeneousCoonsBoundary uAtMaximumV, HomogeneousCoonsBoundary vAtMinimumU,
        HomogeneousCoonsBoundary vAtMaximumU)
    {
        var (uNumerator, uWeight) = PrepareHomogeneousCoonsFamily(uAtMinimumV, uAtMaximumV);
        var (vNumerator, vWeight) = PrepareHomogeneousCoonsFamily(vAtMinimumU, vAtMaximumU);
        var numerator = BlendHomogeneousCoonsComponents(uNumerator, vNumerator);
        var weight = BlendHomogeneousCoonsComponents(uWeight, vWeight);
        var points = new Point3d[numerator.ControlPoints.Length];
        var weights = new double[points.Length];
        for (var i = 0; i < points.Length; i++)
        {
            var w = weight.ControlPoints[i].X;
            if (w <= 0)
                throw new ArithmeticException("The Coons patch has a nonpositive control weight.");
            var p = numerator.ControlPoints[i];
            points[i] = new(p.X / w, p.Y / w, p.Z / w);
            if (!points[i].IsFinite)
                throw new ArithmeticException("A projected Coons control exceeds the finite range.");
            weights[i] = w;
        }
        return new(numerator.DegreeU, numerator.DegreeV, points, numerator.KnotsU, numerator.KnotsV, weights);
    }

    private static (BSplineCurve[] Numerator, BSplineCurve[] Weight) PrepareHomogeneousCoonsFamily(
        HomogeneousCoonsBoundary first, HomogeneousCoonsBoundary last)
    {
        HomogeneousBSplineCurve[] family = [first.Curve, last.Curve, first.CrossDerivative, last.CrossDerivative];
        var numerator = new BSplineCurve[family.Length];
        var weight = new BSplineCurve[family.Length];
        for (var i = 0; i < family.Length; i++)
        {
            var curve = family[i];
            if (curve is null || curve.DomainStart != 0 || curve.DomainEnd != 1)
                throw new ArgumentException("Every Coons curve and field must have the domain [0, 1].");
            var controls = curve.ControlPoints;
            if (curve.Degree == 0)
            {
                foreach (var control in controls)
                    if (control != controls[0])
                        throw new ArgumentException("A degree-zero Coons curve or field must be constant.");
                var value = controls[0].Numerator.AsPoint();
                var w = new Point3d(controls[0].Weight, 0, 0);
                numerator[i] = new(1, [value, value], [0, 0, 1, 1]);
                weight[i] = new(1, [w, w], [0, 0, 1, 1]);
                continue;
            }

            var p = new Point3d[controls.Length];
            var weights = new Point3d[controls.Length];
            for (var j = 0; j < controls.Length; j++)
            {
                p[j] = controls[j].Numerator.AsPoint();
                weights[j] = new(controls[j].Weight, 0, 0);
            }
            numerator[i] = BSplineCurve.CreateUnclamped(curve.Degree, p, curve.Knots);
            weight[i] = BSplineCurve.CreateUnclamped(curve.Degree, weights, curve.Knots);
        }
        return (BSplineCurve.MakeCompatible(numerator, 0), BSplineCurve.MakeCompatible(weight, 0));
    }

    private static BSplineSurface BlendHomogeneousCoonsComponents(BSplineCurve[] u, BSplineCurve[] v)
    {
        var knots = CoonsHermiteKnots(u[0], unitInterval: true);
        var acrossU = BuildCoonsHermiteStrip(v, knots, SurfaceParameterAxis.U);
        var acrossV = BuildCoonsHermiteStrip(u, knots, SurfaceParameterAxis.V);
        var points = new Point3d[16];
        var one = ScaledNumber.From(1);
        for (var i = 0; i < 2; i++)
        for (var j = 0; j < 2; j++)
        {
            var corner = i * 12 + j * 3;
            var uStep = i == 0 ? 4 : -4;
            var vStep = j == 0 ? 1 : -1;
            var uScale = ScaledNumber.From(i == 0 ? 1.0 / 3 : -1.0 / 3);
            var vScale = ScaledNumber.From(j == 0 ? 1.0 / 3 : -1.0 / 3);
            var position = CreateWeightedTaylorControl(CoonsSplineEndpoint(u[j], i), one);
            var du = CreateWeightedTaylorControl(CoonsSplineTangent(u[j], i).AsPoint(), uScale);
            var dv = CreateWeightedTaylorControl(CoonsSplineTangent(v[i], j).AsPoint(), vScale);
            var twist = CreateWeightedTaylorControl(CoonsSplineTangent(u[j + 2], i).AsPoint(), uScale.Multiply(vScale));
            points[corner] = position.ToVector().AsPoint();
            points[corner + uStep] = position.Add(du).ToVector().AsPoint();
            points[corner + vStep] = position.Add(dv).ToVector().AsPoint();
            points[corner + uStep + vStep] = position.Add(du).Add(dv).Add(twist).ToVector().AsPoint();
        }
        var tensor = new BSplineSurface(3, 3, points, knots, knots);
        return CombinePolynomialSurfaceBlends(acrossU, acrossV, tensor, 0);
    }
}
