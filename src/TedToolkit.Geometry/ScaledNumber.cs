namespace TedToolkit.Geometry;

// A significand still has double precision. Separate exponents keep products,
// quotients and derivatives in range until their final conversion to double.
internal readonly record struct ScaledNumber(double Significand, long Exponent) : ISplineControl<ScaledNumber>
{
    public bool IsZero => Significand == 0;

    public static ScaledNumber From(double value) => Normalize(value, 0);

    public static ScaledNumber Blend(ScaledNumber left, ScaledNumber right, double fraction) => Blend(left, right, fraction, 0, 1);

    public static ScaledNumber Blend(ScaledNumber left, ScaledNumber right, double parameter, double lower, double upper)
    {
        if (parameter == lower || left == right)
            return left;
        if (parameter == upper)
            return right;
        var fromStart = From(parameter - lower);
        var fromEnd = From(upper - parameter);
        var width = From(upper - lower);
        if (parameter < lower)
            return left.Add(right.Subtract(left).Multiply(fromStart).Divide(width));
        if (parameter > upper)
            return right.Add(left.Subtract(right).Multiply(fromEnd).Divide(width));
        return left.Multiply(fromEnd).Add(right.Multiply(fromStart)).Divide(width);
    }

    public ScaledNumber Add(ScaledNumber other)
    {
        if (IsZero)
            return other;
        if (other.IsZero)
            return this;
        if (Exponent < other.Exponent)
            return other.Add(this);
        var shift = other.Exponent - Exponent;
        return shift < -54 ? this : Normalize(Significand + Math.ScaleB(other.Significand, (int)shift), Exponent);
    }

    public ScaledNumber Subtract(ScaledNumber other) => Add(new(-other.Significand, other.Exponent));

    public ScaledNumber Multiply(ScaledNumber other) =>
        Normalize(Significand * other.Significand, Exponent + other.Exponent);

    public static ScaledNumber DifferenceOfProducts(ScaledNumber a, ScaledNumber b, ScaledNumber c, ScaledNumber d)
    {
        if (a.IsZero || b.IsZero)
            return default(ScaledNumber).Subtract(c.Multiply(d));
        if (c.IsZero || d.IsZero)
            return a.Multiply(b);

        var exponent = a.Exponent + b.Exponent;
        var shift = c.Exponent + d.Exponent - exponent;
        if (shift > 0)
            return default(ScaledNumber).Subtract(DifferenceOfProducts(c, d, a, b));
        if (shift < -56)
            return a.Multiply(b);

        // Align the second product, then recover its rounding error before subtraction.
        var scaled = Math.ScaleB(c.Significand, (int)shift);
        var product = scaled * d.Significand;
        var correction = Math.FusedMultiplyAdd(-scaled, d.Significand, product);
        return Normalize(Math.FusedMultiplyAdd(a.Significand, b.Significand, -product) + correction, exponent);
    }

    public ScaledNumber Divide(ScaledNumber other) =>
        Normalize(Significand / other.Significand, Exponent - other.Exponent);

    public ScaledNumber SquareRoot()
    {
        var halfExponent = Exponent >> 1;
        return Normalize(Math.Sqrt(Math.ScaleB(Significand, (int)(Exponent & 1))), halfExponent);
    }

    public bool MagnitudeWithin(ScaledNumber bound) =>
        IsZero || (!bound.IsZero && (Exponent < bound.Exponent ||
            (Exponent == bound.Exponent && Math.Abs(Significand) <= Math.Abs(bound.Significand))));

    public double ToDouble() => Math.ScaleB(Significand, (int)Math.Clamp(Exponent, int.MinValue, int.MaxValue));

    private static ScaledNumber Normalize(double value, long exponent)
    {
        if (value == 0)
            return default;
        var shift = Math.ILogB(value);
        return new(Math.ScaleB(value, -shift), exponent + shift);
    }
}
