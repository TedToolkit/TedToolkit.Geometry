// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the height forms and linkage targets in SolidCore's geom/form_fill/linkage.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A required normal derivative and its gradient in the directed tangent frame.</summary>
/// <param name="Value">The required normal derivative for this continuity order.</param>
/// <param name="FirstGradient">The gradient with respect to the transverse curve's first tangent-plane derivative.</param>
/// <param name="SecondGradient">The gradient with respect to its second tangent-plane derivative.</param>
/// <param name="ThirdGradient">The gradient with respect to its third tangent-plane derivative.</param>
public readonly record struct SurfaceLinkageTarget(double Value, Vector2d FirstGradient, Vector2d SecondGradient, Vector2d ThirdGradient);

/// <summary>The local height of a surface above its directed tangent plane, through order two, three, or four.</summary>
/// <remarks>The basis is the seam tangent followed by the leaving tangent, with seam tangent equal to normal cross leaving tangent.</remarks>
public sealed partial class SurfaceLinkageJet
{
    /// <summary>The largest supported geometric continuity order.</summary>
    public const int MaximumOrder = 4;

    private readonly double[] _forms;

    /// <summary>Creates a jet from the binary height forms of successive orders.</summary>
    /// <param name="order">The highest retained order, from two through four.</param>
    /// <param name="forms">The concatenated forms of orders two through <paramref name="order"/>, each starting with the pure seam-tangent coefficient.</param>
    /// <exception cref="ArgumentException">The order, coefficient count, or coefficient values are invalid.</exception>
    public SurfaceLinkageJet(int order, ReadOnlySpan<double> forms)
    {
        if (order is < 2 or > MaximumOrder)
            throw new ArgumentOutOfRangeException(nameof(order));
        if (forms.Length != FormStart(order + 1) || !AllFinite(forms))
            throw new ArgumentException("The height forms require one finite coefficient per monomial.", nameof(forms));
        Order = order;
        _forms = forms.ToArray();
    }

    /// <summary>Gets the highest retained height derivative order.</summary>
    public int Order { get; }

    /// <summary>Gets the coefficients of one form in increasing powers of the leaving coordinate.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The jet does not contain this order.</exception>
    public ReadOnlySpan<double> GetCoefficients(int order)
    {
        if (order < 2 || order > Order)
            throw new ArgumentOutOfRangeException(nameof(order));
        return _forms.AsSpan(FormStart(order), order + 1);
    }

    /// <summary>Evaluates a binary height form in the jet's tangent frame.</summary>
    /// <returns>False if the jet lacks the requested order or the evaluation is nonfinite.</returns>
    public bool TryEvaluateForm(int order, Vector2d direction, out double value)
    {
        value = 0;
        if (order < 2 || order > Order || !IsFinite(direction))
            return false;
        var form = GetCoefficients(order);
        var sum = 0d;
        for (var j = 0; j <= order; j++)
            sum += form[j] * Math.Pow(direction.X, order - j) * Math.Pow(direction.Y, j);
        if (!double.IsFinite(sum))
            return false;
        value = sum;
        return true;
    }

    /// <summary>Writes the required normal derivatives of orders two through <see cref="Order"/>.</summary>
    /// <param name="tangentialDerivatives">Successive curve derivatives in the jet's tangent frame, beginning with the first.</param>
    /// <param name="targets">One entry per retained order, starting with order two. Written on success.</param>
    /// <returns>True when the buffers are large enough and the target values and their gradients are finite.</returns>
    public bool TryEvaluateTargets(ReadOnlySpan<Vector2d> tangentialDerivatives, Span<double> targets)
    {
        if (targets.Length < Order - 1)
            return false;
        Span<SurfaceLinkageTarget> values = stackalloc SurfaceLinkageTarget[MaximumOrder - 1];
        if (!TryLinearize(tangentialDerivatives, values))
            return false;
        for (var i = 0; i < Order - 1; i++)
            targets[i] = values[i].Value;
        return true;
    }

    /// <summary>Writes the required normal derivatives and their exact gradients with respect to the tangent-plane derivatives.</summary>
    /// <param name="tangentialDerivatives">Successive curve derivatives in the jet's tangent frame, beginning with the first.</param>
    /// <param name="targets">One entry per retained order, starting with order two. Written on success.</param>
    /// <returns>True when the input and output spans are large enough and every target and gradient is finite.</returns>
    public bool TryLinearize(ReadOnlySpan<Vector2d> tangentialDerivatives, Span<SurfaceLinkageTarget> targets)
    {
        if (tangentialDerivatives.Length < Order - 1 || targets.Length < Order - 1)
            return false;
        foreach (var vector in tangentialDerivatives[..(Order - 1)])
            if (!IsFinite(vector))
                return false;

        var x = Seed(tangentialDerivatives[0], 0);
        var h2 = GetCoefficients(2);
        Span<ConstraintDual> values = stackalloc ConstraintDual[MaximumOrder - 1];
        values[0] = Quadratic(h2, x, x);
        if (Order >= 3)
        {
            var y = Seed(tangentialDerivatives[1], 2);
            var h3 = GetCoefficients(3);
            values[1] = C(3) * Quadratic(h2, x, y) + Evaluate(h3, x);
            if (Order == 4)
            {
                var z = Seed(tangentialDerivatives[2], 4);
                var xx = x.X * x.X;
                var xy = x.X * x.Y;
                var yy = x.Y * x.Y;
                var cubicX = C(3 * h3[0]) * xx + C(2 * h3[1]) * xy + C(h3[2]) * yy;
                var cubicY = C(h3[1]) * xx + C(2 * h3[2]) * xy + C(3 * h3[3]) * yy;
                // Chain rule for the fourth derivative of a height with zero value and slope at the seam.
                values[2] = C(4) * Quadratic(h2, x, z) + C(3) * Quadratic(h2, y, y) +
                    C(2) * (cubicX * y.X + cubicY * y.Y) + Evaluate(GetCoefficients(4), x);
            }
        }

        Span<SurfaceLinkageTarget> pending = stackalloc SurfaceLinkageTarget[MaximumOrder - 1];
        for (var i = 0; i < Order - 1; i++)
        {
            ref readonly var value = ref values[i];
            var first = new Vector2d(value.GetDerivative(0), value.GetDerivative(1));
            var second = new Vector2d(value.GetDerivative(2), value.GetDerivative(3));
            var third = new Vector2d(value.GetDerivative(4), value.GetDerivative(5));
            if (!(double.IsFinite(value.Value) && IsFinite(first) && IsFinite(second) && IsFinite(third)))
                return false;
            pending[i] = new(value.Value, first, second, third);
        }
        pending[..(Order - 1)].CopyTo(targets);
        return true;
    }

    private static ConstraintDual Evaluate(ReadOnlySpan<double> form, (ConstraintDual X, ConstraintDual Y) argument)
    {
        Span<ConstraintDual> x = stackalloc ConstraintDual[form.Length];
        x[0] = C(1);
        for (var i = 1; i < x.Length; i++)
            x[i] = x[i - 1] * argument.X;
        var y = C(1);
        var result = C(0);
        for (var i = 0; i < form.Length; i++)
        {
            result += C(form[i]) * x[form.Length - 1 - i] * y;
            y *= argument.Y;
        }
        return result;
    }

    private static ConstraintDual Quadratic(ReadOnlySpan<double> form, (ConstraintDual X, ConstraintDual Y) a,
        (ConstraintDual X, ConstraintDual Y) b) => C(form[0]) * a.X * b.X + C(.5 * form[1]) * (a.X * b.Y + a.Y * b.X) + C(form[2]) * a.Y * b.Y;

    private static (ConstraintDual X, ConstraintDual Y) Seed(Vector2d value, int first) =>
        (ConstraintDual.Variable(value.X, first), ConstraintDual.Variable(value.Y, first + 1));

    private static ConstraintDual C(double constant) => ConstraintDual.Constant(constant);

    private static int FormStart(int order) => (order - 2) * (order + 3) / 2;

    private static bool IsFinite(Vector2d value) => double.IsFinite(value.X) && double.IsFinite(value.Y);

    private static bool AllFinite(ReadOnlySpan<double> values)
    {
        foreach (var value in values)
            if (!double.IsFinite(value))
                return false;
        return true;
    }
}
