// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the rational quotient evaluation in NL_CrvNurb.cpp, USD BRep v1.0.2.
// See SolidCore's nurbs/crv_adv/p1.rs for homogeneous point and derivative evaluation.

namespace TedToolkit.Geometry;

public sealed partial class HomogeneousBSplineCurve
{
    internal (HomogeneousPoint3d Point, HomogeneousPoint3d First, HomogeneousPoint3d Second) EvaluateHomogeneousJet(double parameter)
    {
        Span<HomogeneousPoint3d> derivatives = stackalloc HomogeneousPoint3d[2];
        var point = EvaluateHomogeneousDerivatives(parameter, derivatives);
        return (point, derivatives[0], derivatives[1]);
    }

    /// <summary>Evaluates the homogeneous point and its derivatives before Cartesian projection.</summary>
    /// <param name="parameter">A finite parameter in the closed active domain.</param>
    /// <param name="derivatives">The output span starting with the first derivative. Orders above the degree are zero.</param>
    /// <param name="side">The span to use at an interior knot. An endpoint uses its in-domain span.</param>
    /// <returns>The homogeneous point, which may have zero weight.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The parameter or side is invalid.</exception>
    /// <exception cref="ArithmeticException">An evaluated value or the required workspace exceeds the supported range.</exception>
    public HomogeneousPoint3d EvaluateHomogeneousDerivatives(double parameter, Span<HomogeneousPoint3d> derivatives,
        SplineKnotSide side = SplineKnotSide.Right)
    {
        var count = Math.Min(derivatives.Length, Degree) + 1;
        if (4L * count > Array.MaxLength)
            throw new ArithmeticException("The homogeneous derivative workspace exceeds the supported size.");

        Span<ScaledNumber> values = count <= 32 ? stackalloc ScaledNumber[4 * count] : new ScaledNumber[4 * count];
        EvaluateTaylor(parameter, side, values);
        var multiplier = ScaledNumber.From(1);
        var point = Read(values, count, 0, multiplier);
        for (var order = 1; order < count; order++)
        {
            multiplier = multiplier.Multiply(ScaledNumber.From(order));
            derivatives[order - 1] = Read(values, count, order, multiplier);
        }
        derivatives[(count - 1)..].Clear();
        return point;

        static HomogeneousPoint3d Read(ReadOnlySpan<ScaledNumber> values, int count, int order, ScaledNumber multiplier) =>
            new ProjectiveControl(values[order], values[count + order], values[2 * count + order], values[3 * count + order])
                .Scale(multiplier).ToPoint();
    }

    private void EvaluateTaylor(double parameter, SplineKnotSide side, Span<ScaledNumber> values,
        bool continueEndSpan = false, bool extrapolate = false)
    {
        var min = continueEndSpan ? _knots[0] : DomainStart;
        var max = continueEndSpan ? _knots[^1] : DomainEnd;
        if (!double.IsFinite(parameter) || !extrapolate && !(parameter >= min && parameter <= max))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        if (side is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(side));

        var locator = Math.Clamp(parameter, DomainStart, DomainEnd);
        var span = SplineBasis.FindSpan(_knots, Degree, locator, side);
        var first = span - Degree;
        var count = Degree + 1;
        var polynomialCount = values.Length / 4;
        Span<ScaledNumber> controls = count <= 32 ? stackalloc ScaledNumber[count] : new ScaledNumber[count];
        Span<ScaledNumber> work = count <= 32 ? stackalloc ScaledNumber[count] : new ScaledNumber[count];
        for (var dimension = 0; dimension < 4; dimension++)
        {
            for (var i = 0; i < count; i++)
            {
                var point = _controls[first + i];
                controls[i] = ScaledNumber.From(dimension switch
                {
                    0 => point.Numerator.X,
                    1 => point.Numerator.Y,
                    2 => point.Numerator.Z,
                    _ => point.Weight,
                });
            }

            for (var k = 0; k < polynomialCount; k++)
            {
                var activeCount = count - k;
                if (k > 0)
                {
                    // The factor 1/k keeps the control differences in Taylor coefficient units.
                    var factor = ScaledNumber.From(activeCount).Divide(ScaledNumber.From(k));
                    for (var i = 0; i < activeCount; i++)
                    {
                        var width = _knots[first + i + Degree + 1] - _knots[first + i + k];
                        controls[i] = controls[i + 1].Subtract(controls[i]).Multiply(factor).Divide(ScaledNumber.From(width));
                    }
                }
                controls[..activeCount].CopyTo(work);
                values[dimension * polynomialCount + k] = EvaluateActiveControls(parameter, first, k, work[..activeCount]);
            }
        }
    }

    private ScaledNumber EvaluateActiveControls(double parameter, int first, int order, Span<ScaledNumber> work)
    {
        // Differentiating drops one knot from either end at each order. Evaluate the
        // reduced control polygon with de Boor, keeping both weighted terms in range.
        for (var level = 1; level < work.Length; level++)
        {
            for (var i = work.Length - 1; i >= level; i--)
            {
                var lower = _knots[first + i + order];
                var upper = _knots[first + i + Degree + 1 - level];
                if (parameter == lower || work[i] == work[i - 1])
                    work[i] = work[i - 1];
                else if (parameter != upper)
                    work[i] = work[i - 1].Multiply(ScaledNumber.From(upper - parameter))
                        .Add(work[i].Multiply(ScaledNumber.From(parameter - lower))).Divide(ScaledNumber.From(upper - lower));
            }
        }
        return work[^1];
    }

    private static void ProjectTaylor(ReadOnlySpan<ScaledNumber> numerators, ReadOnlySpan<ScaledNumber> weights,
        Span<ScaledNumber> projected, Span<double> derivatives)
    {
        var factorial = ScaledNumber.From(1);
        for (var i = 0; i < projected.Length; i++)
        {
            var numerator = i < numerators.Length ? numerators[i] : default;
            for (var j = 1; j <= i && j < weights.Length; j++)
                numerator = numerator.Subtract(weights[j].Multiply(projected[i - j]));
            projected[i] = numerator.Divide(weights[0]);
            if (i > 1)
                factorial = factorial.Multiply(ScaledNumber.From(i));
            var derivative = projected[i].Multiply(factorial).ToDouble();
            if (!double.IsFinite(derivative))
                throw new ArithmeticException("A projected curve value exceeds the finite coordinate range.");
            derivatives[i] = derivative;
        }
    }

}
