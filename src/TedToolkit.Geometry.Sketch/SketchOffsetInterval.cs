namespace TedToolkit.Geometry.Sketch;

// Interval operations enclose the floating-point result on each side. The
// homogeneous source is kept in a local frame before building derivative hulls.
internal readonly record struct SketchOffsetInterval(double Lower, double Upper)
{
    public static SketchOffsetInterval At(double value) => new(value, value);
    public static SketchOffsetInterval Enclose(double lower, double upper) => new(Math.BitDecrement(lower), Math.BitIncrement(upper));
    public double Magnitude => Math.Max(Math.Abs(Lower), Math.Abs(Upper));
    public double Separation => Lower <= 0 && Upper >= 0 ? 0 : Math.Min(Math.Abs(Lower), Math.Abs(Upper));
    public double Midpoint => Lower + (Upper - Lower) * .5;
    public bool IsFinite => double.IsFinite(Lower) && double.IsFinite(Upper) && Lower <= Upper;

    public static SketchOffsetInterval operator +(SketchOffsetInterval a, SketchOffsetInterval b) =>
        Enclose(a.Lower + b.Lower, a.Upper + b.Upper);

    public static SketchOffsetInterval operator -(SketchOffsetInterval a, SketchOffsetInterval b) =>
        Enclose(a.Lower - b.Upper, a.Upper - b.Lower);

    public static SketchOffsetInterval operator *(SketchOffsetInterval a, SketchOffsetInterval b)
    {
        var aa = a.Lower * b.Lower;
        var ab = a.Lower * b.Upper;
        var ba = a.Upper * b.Lower;
        var bb = a.Upper * b.Upper;
        return Enclose(Math.Min(Math.Min(aa, ab), Math.Min(ba, bb)), Math.Max(Math.Max(aa, ab), Math.Max(ba, bb)));
    }

    public SketchOffsetInterval DividePositive(SketchOffsetInterval denominator)
    {
        if (!(denominator.Lower > 0 && denominator.IsFinite))
            throw new ArithmeticException("The offset certificate cannot bound a positive denominator.");
        return this * Enclose(1 / denominator.Upper, 1 / denominator.Lower);
    }

    public static SketchOffsetInterval Union(SketchOffsetInterval a, SketchOffsetInterval b) =>
        new(Math.Min(a.Lower, b.Lower), Math.Max(a.Upper, b.Upper));
}

internal readonly record struct SketchOffsetVectorBounds(SketchOffsetInterval X, SketchOffsetInterval Y)
{
    public static SketchOffsetVectorBounds At(double x, double y) => new(SketchOffsetInterval.At(x), SketchOffsetInterval.At(y));
    public Point2d Midpoint => new(X.Midpoint, Y.Midpoint);
    public SketchOffsetInterval Length => new(BoundLength(X.Separation, Y.Separation).Lower,
        BoundLength(X.Magnitude, Y.Magnitude).Upper);
    public SketchOffsetVectorBounds Left => new(new(-Y.Upper, -Y.Lower), X);

    public static SketchOffsetVectorBounds operator +(SketchOffsetVectorBounds a, SketchOffsetVectorBounds b) => new(a.X + b.X, a.Y + b.Y);
    public static SketchOffsetVectorBounds operator -(SketchOffsetVectorBounds a, SketchOffsetVectorBounds b) => new(a.X - b.X, a.Y - b.Y);
    public static SketchOffsetVectorBounds operator *(SketchOffsetVectorBounds a, SketchOffsetInterval b) => new(a.X * b, a.Y * b);
    public SketchOffsetVectorBounds DividePositive(SketchOffsetInterval scale) => new(X.DividePositive(scale), Y.DividePositive(scale));
    public SketchOffsetInterval Cross(SketchOffsetVectorBounds other) => X * other.Y - Y * other.X;
    public SketchOffsetInterval Dot(SketchOffsetVectorBounds other) => X * other.X + Y * other.Y;

    public static SketchOffsetVectorBounds Union(SketchOffsetVectorBounds a, SketchOffsetVectorBounds b) =>
        new(SketchOffsetInterval.Union(a.X, b.X), SketchOffsetInterval.Union(a.Y, b.Y));

    private static SketchOffsetInterval BoundLength(double x, double y)
    {
        var scale = Math.Max(x, y);
        if (scale == 0)
            return SketchOffsetInterval.At(0);
        if (!double.IsFinite(scale))
            return new(0, double.PositiveInfinity);
        var ratio = Math.Min(x, y) / scale;
        var enclosure = SketchOffsetInterval.Enclose(ratio, ratio);
        var squared = SketchOffsetInterval.At(1) + enclosure * enclosure;
        return SketchOffsetInterval.Enclose(Math.Sqrt(squared.Lower), Math.Sqrt(squared.Upper)) * SketchOffsetInterval.At(scale);
    }
}
