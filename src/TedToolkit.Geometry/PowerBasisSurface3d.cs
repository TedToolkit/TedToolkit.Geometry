// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts nurbs/math.rs power-basis surface evaluation. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>A polynomial or rational surface with coefficients in the bivariate power basis.</summary>
/// <remarks>Coefficient (i, j) multiplies u to the power i and v to the power j. V varies fastest in the coefficient net.</remarks>
public sealed class PowerBasisSurface3d : ISurface3d
{
    private readonly HomogeneousPoint3d[] _coefficients;

    /// <summary>Copies a rectangular net of Cartesian polynomial coefficients.</summary>
    /// <param name="degreeU">The nonnegative degree in U.</param>
    /// <param name="degreeV">The nonnegative degree in V.</param>
    /// <param name="coefficients">The coefficients in increasing powers, with V varying fastest.</param>
    /// <exception cref="ArgumentException">A degree, coefficient, or net size is invalid.</exception>
    public PowerBasisSurface3d(int degreeU, int degreeV, ReadOnlySpan<Vector3d> coefficients)
    {
        ValidateSize(degreeU, degreeV, coefficients.Length);
        _coefficients = new HomogeneousPoint3d[coefficients.Length];
        for (var i = 0; i < coefficients.Length; i++)
        {
            if (!coefficients[i].IsFinite)
                throw new ArgumentException("The coefficients must be finite.", nameof(coefficients));
            _coefficients[i] = new(coefficients[i], i == 0 ? 1 : 0);
        }
        DegreeU = degreeU;
        DegreeV = degreeV;
    }

    /// <summary>Copies a rectangular net of coefficients for the numerator and denominator polynomials.</summary>
    /// <param name="degreeU">The nonnegative degree in U.</param>
    /// <param name="degreeV">The nonnegative degree in V.</param>
    /// <param name="coefficients">The homogeneous coefficients in increasing powers, with V varying fastest.</param>
    /// <exception cref="ArgumentException">A degree, coefficient, or net size is invalid.</exception>
    public PowerBasisSurface3d(int degreeU, int degreeV, ReadOnlySpan<HomogeneousPoint3d> coefficients)
    {
        ValidateSize(degreeU, degreeV, coefficients.Length);
        foreach (var coefficient in coefficients)
            if (!coefficient.Numerator.IsFinite || !double.IsFinite(coefficient.Weight))
                throw new ArgumentException("The coefficients must be finite.", nameof(coefficients));
        _coefficients = coefficients.ToArray();
        DegreeU = degreeU;
        DegreeV = degreeV;
        IsRational = true;
    }

    /// <summary>Gets the degree in U.</summary>
    public int DegreeU { get; }

    /// <summary>Gets the degree in V.</summary>
    public int DegreeV { get; }

    /// <summary>Gets whether the surface was defined with a denominator polynomial.</summary>
    public bool IsRational { get; }

    /// <summary>Gets the homogeneous coefficients, with a constant denominator of one for polynomial surfaces.</summary>
    public ReadOnlySpan<HomogeneousPoint3d> Coefficients => _coefficients;

    /// <inheritdoc/>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is nonfinite.</exception>
    /// <exception cref="ArithmeticException">The denominator is zero or the projected point is nonfinite.</exception>
    public Point3d Evaluate(double u, double v) => EvaluateCore(u, v, DegreeU, DegreeV, order: 0).Position;

    /// <inheritdoc/>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is nonfinite.</exception>
    /// <exception cref="ArithmeticException">The denominator is zero or a projected value is nonfinite.</exception>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v)
    {
        var jet = EvaluateCore(u, v, DegreeU, DegreeV, order: 1);
        return (jet.Position, jet.DerivativeU, jet.DerivativeV);
    }

    /// <summary>Evaluates the position and all first and second partial derivatives.</summary>
    /// <param name="u">The finite polynomial argument in U.</param>
    /// <param name="v">The finite polynomial argument in V.</param>
    /// <returns>The point and partials in the original parameters.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is nonfinite.</exception>
    /// <exception cref="ArithmeticException">The denominator is zero or a projected value is nonfinite.</exception>
    public SurfaceDerivatives3d EvaluateJet(double u, double v) => EvaluateCore(u, v, DegreeU, DegreeV, order: 2);

    internal SurfaceDerivatives3d EvaluateCore(double u, double v, int degreeU, int degreeV, int order)
    {
        if (!double.IsFinite(u))
            throw new ArgumentOutOfRangeException(nameof(u));
        if (!double.IsFinite(v))
            throw new ArgumentOutOfRangeException(nameof(v));
        var x = ScaledNumber.From(u);
        var y = ScaledNumber.From(v);
        var two = ScaledNumber.From(2);
        Term value = default;
        Term du = default;
        Term dv = default;
        Term duu = default;
        Term duv = default;
        Term dvv = default;
        // Horner's recurrence also evaluates each differentiated polynomial in the same pass.
        for (var i = degreeU; i >= 0; i--)
        {
            Term row = default;
            Term rowDerivative = default;
            Term rowSecond = default;
            for (var j = degreeV; j >= 0; j--)
            {
                if (order >= 2)
                    rowSecond = rowSecond.MultiplyAdd(y, rowDerivative.Scale(two));
                if (order >= 1)
                    rowDerivative = rowDerivative.MultiplyAdd(y, row);
                var coefficient = _coefficients[i * (DegreeV + 1) + j];
                row = row.MultiplyAdd(y, new(ScaledVector3d.From(coefficient.Numerator), ScaledNumber.From(coefficient.Weight)));
            }
            if (order >= 2)
            {
                duu = duu.MultiplyAdd(x, du.Scale(two));
                duv = duv.MultiplyAdd(x, dv);
                dvv = dvv.MultiplyAdd(x, rowSecond);
            }
            if (order >= 1)
            {
                du = du.MultiplyAdd(x, value);
                dv = dv.MultiplyAdd(x, rowDerivative);
            }
            value = value.MultiplyAdd(x, row);
        }

        if (value.Weight.IsZero)
            throw new ArithmeticException("The evaluated surface denominator is zero.");
        var inverse = ScaledNumber.From(1).Divide(value.Weight);
        var position = value.Numerator.Scale(inverse);
        var derivativeU = ProjectDerivative(du, default, default);
        var derivativeV = ProjectDerivative(dv, default, default);
        if (order < 2)
            return new(Finite(position).AsPoint(), Finite(derivativeU), Finite(derivativeV), default, default, default);
        return new(Finite(position).AsPoint(), Finite(derivativeU), Finite(derivativeV),
            Finite(ProjectDerivative(duu, derivativeU.Scale(du.Weight.Multiply(two)), default)),
            Finite(ProjectDerivative(duv, derivativeU.Scale(dv.Weight), derivativeV.Scale(du.Weight))),
            Finite(ProjectDerivative(dvv, derivativeV.Scale(dv.Weight.Multiply(two)), default)));

        ScaledVector3d ProjectDerivative(Term derivative, ScaledVector3d first, ScaledVector3d second) =>
            derivative.Numerator.Subtract(position.Scale(derivative.Weight)).Subtract(first).Subtract(second).Scale(inverse);

        static Vector3d Finite(ScaledVector3d scaled)
        {
            var value = scaled.ToVector();
            if (!value.IsFinite)
                throw new ArithmeticException("The power-basis surface evaluation exceeds the finite coordinate range.");
            return value;
        }
    }

    private static void ValidateSize(int u, int v, int count)
    {
        if (u < 0 || v < 0 || (u + 1L) * (v + 1L) != count)
            throw new ArgumentException("The coefficient count must match both nonnegative degrees.");
    }

    private readonly record struct Term(ScaledVector3d Numerator, ScaledNumber Weight)
    {
        internal Term MultiplyAdd(ScaledNumber scale, Term addend) =>
            new(Numerator.Scale(scale).Add(addend.Numerator), Weight.Multiply(scale).Add(addend.Weight));

        internal Term Scale(ScaledNumber factor) => new(Numerator.Scale(factor), Weight.Multiply(factor));
    }
}
