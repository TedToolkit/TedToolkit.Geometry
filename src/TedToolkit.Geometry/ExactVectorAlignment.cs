using System.Numerics;

namespace TedToolkit.Geometry;

internal static class ExactVectorAlignment
{
    internal static bool IsParallel(Vector3d a, Vector3d b)
    {
        if (FloatingPointExpansion.TryCross(a, b, out var cross) &&
            IsFinite(cross.X) && IsFinite(cross.Y) && IsFinite(cross.Z))
            return FloatingPointExpansion.IsZero(cross.X) && FloatingPointExpansion.IsZero(cross.Y) &&
                FloatingPointExpansion.IsZero(cross.Z);

        // Exact integer significands still resolve products outside the expansion's exponent range.
        return SumIsZero([Product(a.X, b.Y, 1), Product(-a.Y, b.X, 1)]) &&
            SumIsZero([Product(a.Y, b.Z, 1), Product(-a.Z, b.Y, 1)]) &&
            SumIsZero([Product(a.Z, b.X, 1), Product(-a.X, b.Z, 1)]);
    }

    internal static bool IsCoplanar(Vector3d a, Vector3d b, Vector3d c)
    {
        if (FloatingPointExpansion.TryDeterminant(a, b, c, out var determinant) && IsFinite(determinant))
            return FloatingPointExpansion.IsZero(determinant);
        return SumIsZero([Product(a.X, b.Y, c.Z), Product(a.Y, b.Z, c.X), Product(a.Z, b.X, c.Y),
            Product(-a.X, b.Z, c.Y), Product(-a.Y, b.X, c.Z), Product(-a.Z, b.Y, c.X)]);
    }

    internal static bool HaveSameAffineParameter(double a, double a0, double a1, double b, double b0, double b1)
    {
        // Compare (a - a0) (b1 - b0) = (b - b0) (a1 - a0) without rounding either ratio.
        return SumIsZero([Product(a, b1, 1), Product(-a, b0, 1), Product(-a0, b1, 1), Product(a0, b0, 1),
            Product(-b, a1, 1), Product(b, a0, 1), Product(b0, a1, 1), Product(-b0, a0, 1)]);
    }

    // Certifies the stored translation of one affine coordinate without rounding intermediate products.
    internal static bool HasExactAffineImage(Point3d source, Vector3d row, double origin, double image) =>
        SumIsZero([Product(source.X, row.X, 1), Product(source.Y, row.Y, 1), Product(source.Z, row.Z, 1),
            Product(origin, 1, 1), Product(-image, 1, 1)]);

    internal static bool HasExactOffset(double start, double end, double offset) =>
        SumIsZero([Product(end, 1, 1), Product(-start, 1, 1), Product(-offset, 1, 1)]);

    internal static bool HaveSameProjectiveParameter(double a, double a0, double a1, double b, double b0, double b1, double rate)
    {
        // Compare (b - b0)(a1 - a) = rate * (a - a0)(b1 - b).
        return SumIsZero([Product(b, a1, 1), Product(-b, a, 1), Product(-b0, a1, 1), Product(b0, a, 1),
            Product(-a, b1, rate), Product(a, b, rate), Product(a0, b1, rate), Product(-a0, b, rate)]);
    }

    private static bool IsFinite(ReadOnlySpan<double> expansion)
    {
        foreach (var component in expansion)
            if (!double.IsFinite(component))
                return false;
        return true;
    }

    private static (BigInteger Value, int Power) Product(double a, double b, double c)
    {
        var x = Read(a);
        var y = Read(b);
        var z = Read(c);
        return ((BigInteger)x.Value * y.Value * z.Value, x.Power + y.Power + z.Power);
    }

    private static bool SumIsZero(ReadOnlySpan<(BigInteger Value, int Power)> terms)
    {
        var power = terms[0].Power;
        foreach (var term in terms[1..])
            power = Math.Min(power, term.Power);
        var sum = BigInteger.Zero;
        foreach (var term in terms)
            sum += term.Value << (term.Power - power);
        return sum.IsZero;
    }

    private static (long Value, int Power) Read(double value)
    {
        var bits = BitConverter.DoubleToInt64Bits(value);
        var exponent = (int)((bits >> 52) & 0x7ff);
        var size = bits & 0x000fffffffffffffL;
        if (exponent != 0)
            size |= 1L << 52;
        return (bits < 0 ? -size : size, Math.Max(1, exponent) - 1075);
    }
}
