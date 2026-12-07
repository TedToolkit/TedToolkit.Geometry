// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the fractional parameter maps in SolidCore's nurbs/crv_adv/p2.rs.

namespace TedToolkit.Geometry;

public sealed partial class HomogeneousBSplineCurve
{
    /// <summary>Maps the parameter through s = (alpha * t + beta) / (gamma * t + delta).</summary>
    /// <param name="alpha">The linear numerator coefficient.</param>
    /// <param name="beta">The constant numerator coefficient.</param>
    /// <param name="gamma">The linear denominator coefficient.</param>
    /// <param name="delta">The constant denominator coefficient.</param>
    /// <returns>The same projective locus on the mapped parameter interval, including exterior knots.</returns>
    /// <remarks>The map must increase on the complete knot interval. Signed and zero control weights retain their signs.
    /// A common power of two can scale the output coordinates to keep them representable.</remarks>
    /// <exception cref="ArgumentException">A coefficient is nonfinite, the determinant is nonpositive, or the map has a pole on the knot interval.</exception>
    /// <exception cref="ArithmeticException">Mapped knots or coordinates cannot be represented.</exception>
    public HomogeneousBSplineCurve ReparameterizeProjective(double alpha, double beta, double gamma, double delta)
    {
        if (!double.IsFinite(alpha) || !double.IsFinite(beta) || !double.IsFinite(gamma) || !double.IsFinite(delta))
            throw new ArgumentException("All projective map coefficients must be finite.");
        var a = ScaledNumber.From(alpha);
        var b = ScaledNumber.From(beta);
        var c = ScaledNumber.From(gamma);
        var d = ScaledNumber.From(delta);
        var determinant = ScaledNumber.DifferenceOfProducts(a, d, b, c);
        if (!(determinant.Significand > 0))
            throw new ArgumentException("The projective map must have a positive determinant.");

        var mapped = new double[_knots.Length];
        var factors = new ScaledNumber[_knots.Length];
        var sign = Math.Sign(c.Multiply(ScaledNumber.From(_knots[0])).Add(d).Significand);
        for (var i = 0; i < mapped.Length; i++)
        {
            var t = ScaledNumber.From(_knots[i]);
            var divisor = c.Multiply(t).Add(d);
            if (divisor.IsZero || Math.Sign(divisor.Significand) != sign)
                throw new ArgumentException("The projective map has a pole on the complete knot interval.");
            mapped[i] = a.Multiply(t).Add(b).Divide(divisor).ToDouble();
            factors[i] = determinant.Divide(new(Math.Abs(divisor.Significand), divisor.Exponent));
        }
        SplineKnots.ValidateMappedKnots(_knots, mapped);

        var controls = new ProjectiveControl[_controls.Length];
        for (var i = 0; i < controls.Length; i++)
            controls[i] = ProjectiveControl.From(_controls[i]).Scale(ReadKnotFactor(factors, i, Degree));
        return new(Degree, RestoreProjectiveControls(controls), mapped);
    }

    /// <summary>Changes the endpoint weights by a projective parameter map that keeps both active endpoints fixed.</summary>
    /// <param name="startWeight">The requested nonzero finite start weight.</param>
    /// <param name="endWeight">The requested nonzero finite end weight.</param>
    /// <returns>The clamped curve on the original active domain with the requested endpoint weights.</returns>
    /// <remarks>This operation requires a positive degree. Each requested weight must have the sign of the corresponding clamped weight.</remarks>
    /// <exception cref="ArgumentException">The degree or endpoint weights are incompatible.</exception>
    /// <exception cref="ArithmeticException">A mapped knot or control cannot be represented with the requested weights.</exception>
    public HomogeneousBSplineCurve ReparameterizeEndpointWeights(double startWeight, double endWeight)
    {
        if (Degree == 0)
            throw new ArgumentException("Changing two endpoint weights requires positive degree.");
        var source = ClampEndpoint(atStart: true).ClampEndpoint(atStart: false);
        var first = ReadRoot(source._controls[0].Weight, startWeight, Degree, nameof(startWeight));
        var last = ReadRoot(source._controls[^1].Weight, endWeight, Degree, nameof(endWeight));
        var domain = new ParameterInterval(DomainStart, DomainEnd);
        var mapped = new double[source._knots.Length];
        var factors = new ScaledNumber[mapped.Length];
        var width = ScaledNumber.From(domain.Length);
        var unit = ScaledNumber.From(1);
        for (var i = 0; i < mapped.Length; i++)
        {
            var t = source._knots[i];
            var right = last.Multiply(ScaledNumber.From(t - domain.Min).Divide(width));
            var left = first.Multiply(ScaledNumber.From(domain.Max - t).Divide(width));
            var sum = left.Add(right);
            mapped[i] = t == domain.Min || t == domain.Max ? t : domain.Evaluate(right.Divide(sum).ToDouble());
            factors[i] = unit.Divide(sum);
        }
        SplineKnots.ValidateMappedKnots(source._knots, mapped);

        var controls = new HomogeneousPoint3d[source._controls.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            var original = ProjectiveControl.From(source._controls[i]);
            var factor = ReadKnotFactor(factors, i, Degree);
            var value = original.Scale(factor);
            if (i == 0 || i == controls.Length - 1)
            {
                var requested = ScaledNumber.From(i == 0 ? startWeight : endWeight);
                value = original.Scale(requested.Divide(original.Weight)) with { Weight = requested };
            }
            controls[i] = value.ToPoint();
            var stored = controls[i];
            if (!value.X.IsZero && stored.Numerator.X == 0 || !value.Y.IsZero && stored.Numerator.Y == 0 ||
                !value.Z.IsZero && stored.Numerator.Z == 0 || !value.Weight.IsZero && stored.Weight == 0)
                throw new ArithmeticException("A reparameterized nonzero coordinate underflows.");
        }
        return new(Degree, controls, mapped);

        static ScaledNumber ReadRoot(double original, double requested, int degree, string argument)
        {
            if (!double.IsFinite(requested) || requested == 0 || original == 0 || Math.Sign(requested) != Math.Sign(original))
                throw new ArgumentException("The weight must be finite, nonzero and have the original endpoint's sign.", argument);
            var ratio = ScaledNumber.From(original).Divide(ScaledNumber.From(requested));
            var exponent = Math.DivRem(ratio.Exponent, degree, out var remainder);
            var significand = Math.Pow(ratio.Significand, 1d / degree) * Math.Pow(2, (double)remainder / degree);
            return ScaledNumber.From(significand).Multiply(new(1, exponent));
        }
    }

    private static ScaledNumber ReadKnotFactor(ReadOnlySpan<ScaledNumber> factors, int index, int degree)
    {
        var value = ScaledNumber.From(1);
        for (var j = 1; j <= degree; j++)
            value = value.Multiply(factors[index + j]);
        return value;
    }

    private static HomogeneousPoint3d[] RestoreProjectiveControls(ReadOnlySpan<ProjectiveControl> controls)
    {
        var min = long.MaxValue;
        var max = long.MinValue;
        foreach (var control in controls)
        {
            Visit(control.X);
            Visit(control.Y);
            Visit(control.Z);
            Visit(control.Weight);
        }

        var shift = 0L;
        if (min <= max && (min < -1074 || max > 1023))
        {
            if (max - 1023 > min + 1074)
                throw new ArithmeticException("The projective controls exceed the representable exponent range.");
            shift = Math.Clamp(max, max - 1023, min + 1074);
        }
        var scale = new ScaledNumber(1, -shift);
        var points = new HomogeneousPoint3d[controls.Length];
        for (var i = 0; i < points.Length; i++)
            points[i] = controls[i].Scale(scale).ToPoint();
        return points;

        void Visit(ScaledNumber value)
        {
            if (value.IsZero)
                return;
            min = Math.Min(min, value.Exponent);
            max = Math.Max(max, value.Exponent);
        }
    }
}
