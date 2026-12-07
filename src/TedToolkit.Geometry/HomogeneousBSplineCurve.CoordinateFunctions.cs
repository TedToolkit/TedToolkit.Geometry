// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts num_and_denom, denom_func and curve_from_num_and_denom in SolidCore's crv_basic.rs.

namespace TedToolkit.Geometry;

public sealed partial class HomogeneousBSplineCurve
{
    /// <summary>Extracts the scalar functions of the four homogeneous coordinates on the expanded knot basis.</summary>
    /// <returns>The three numerator components and the denominator, including signed and zero coefficients.</returns>
    public (BSplineCurveFunction X, BSplineCurveFunction Y, BSplineCurveFunction Z, BSplineCurveFunction Weight)
        GetCoordinateFunctions()
    {
        var x = new double[_controls.Length];
        var y = new double[_controls.Length];
        var z = new double[_controls.Length];
        var w = new double[_controls.Length];
        for (var i = 0; i < _controls.Length; i++)
        {
            var control = _controls[i];
            x[i] = control.Numerator.X;
            y[i] = control.Numerator.Y;
            z[i] = control.Numerator.Z;
            w[i] = control.Weight;
        }
        return (new(Degree, x, _knots), new(Degree, y, _knots), new(Degree, z, _knots), new(Degree, w, _knots));
    }

    /// <summary>Extracts the scalar weight function without evaluating the Cartesian curve.</summary>
    public BSplineCurveFunction GetWeightFunction()
    {
        var weights = new double[_controls.Length];
        for (var i = 0; i < weights.Length; i++)
            weights[i] = _controls[i].Weight;
        return new(Degree, weights, _knots);
    }

    /// <summary>Builds a homogeneous curve from component functions with the same expanded knot basis.</summary>
    /// <param name="x">The X numerator component.</param>
    /// <param name="y">The Y numerator component.</param>
    /// <param name="z">The Z numerator component.</param>
    /// <param name="weight">The denominator. Null uses the constant unit weight.</param>
    /// <exception cref="ArgumentNullException">A numerator component is null.</exception>
    /// <exception cref="ArgumentException">The component degrees or knot vectors differ.</exception>
    public static HomogeneousBSplineCurve FromCoordinateFunctions(BSplineCurveFunction x, BSplineCurveFunction y,
        BSplineCurveFunction z, BSplineCurveFunction? weight = null)
    {
        ArgumentNullException.ThrowIfNull(x);
        ArgumentNullException.ThrowIfNull(y);
        ArgumentNullException.ThrowIfNull(z);
        ValidateComponent(y, nameof(y));
        ValidateComponent(z, nameof(z));
        if (weight is not null)
            ValidateComponent(weight, nameof(weight));

        var controls = new HomogeneousPoint3d[x.Coefficients.Length];
        for (var i = 0; i < controls.Length; i++)
            controls[i] = new(new(x.Coefficients[i], y.Coefficients[i], z.Coefficients[i]), weight is null ? 1 : weight.Coefficients[i]);
        return new(x.Degree, controls, x.Knots);

        void ValidateComponent(BSplineCurveFunction component, string argument)
        {
            if (component.Degree != x.Degree || !component.Knots.SequenceEqual(x.Knots))
                throw new ArgumentException("Every coordinate function must use the same degree and expanded knot vector.", argument);
        }
    }
}
