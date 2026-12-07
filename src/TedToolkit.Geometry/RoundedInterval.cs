namespace TedToolkit.Geometry;

internal readonly partial record struct RoundedInterval(double Low, double High)
{
    internal static RoundedInterval Whole => new(double.NegativeInfinity, double.PositiveInfinity);
    public double Magnitude => Math.Max(Math.Abs(Low), Math.Abs(High));
    public static implicit operator RoundedInterval(double point) => new(point, point);
    public static RoundedInterval Outward(double low, double high) =>
        low <= high ? new(Math.BitDecrement(low), Math.BitIncrement(high)) : Whole;
    public RoundedInterval Hull(RoundedInterval other) => new(Math.Min(Low, other.Low), Math.Max(High, other.High));
    public RoundedInterval Square() => Low <= 0 && High >= 0
        ? new(0, Math.BitIncrement(Magnitude * Magnitude))
        : Outward(Math.Min(Low * Low, High * High), Magnitude * Magnitude);

    public static RoundedInterval operator +(RoundedInterval a, RoundedInterval b) =>
        a == default ? b : b == default ? a : Outward(a.Low + b.Low, a.High + b.High);
    public static RoundedInterval operator -(RoundedInterval a, RoundedInterval b) =>
        b == default ? a : Outward(a.Low - b.High, a.High - b.Low);
    public static RoundedInterval operator *(RoundedInterval a, RoundedInterval b)
    {
        if (a == default || b == default)
            return default;
        var ll = a.Low * b.Low;
        var lh = a.Low * b.High;
        var hl = a.High * b.Low;
        var hh = a.High * b.High;
        return Outward(Math.Min(Math.Min(ll, lh), Math.Min(hl, hh)), Math.Max(Math.Max(ll, lh), Math.Max(hl, hh)));
    }
    public static RoundedInterval operator /(RoundedInterval a, RoundedInterval b) =>
        b.Low <= 0 && b.High >= 0 ? Whole : a * Outward(1 / b.High, 1 / b.Low);
}
