// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry;

internal readonly record struct RoundedVector3d(RoundedInterval X, RoundedInterval Y, RoundedInterval Z)
{
    internal RoundedVector3d(Point3d point) : this(point.X, point.Y, point.Z) { }

    internal RoundedVector3d(Vector3d vector) : this(vector.X, vector.Y, vector.Z) { }

    internal bool IsFinite => double.IsFinite(X.Low) && double.IsFinite(X.High) &&
        double.IsFinite(Y.Low) && double.IsFinite(Y.High) && double.IsFinite(Z.Low) && double.IsFinite(Z.High);

    internal bool IsPoint => X.Low == X.High && Y.Low == Y.High && Z.Low == Z.High;

    public static RoundedVector3d operator +(RoundedVector3d a, RoundedVector3d b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static RoundedVector3d operator -(RoundedVector3d a, RoundedVector3d b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    public static RoundedVector3d operator *(RoundedVector3d a, RoundedInterval b) => new(a.X * b, a.Y * b, a.Z * b);
    public static RoundedVector3d operator /(RoundedVector3d a, RoundedInterval b) => new(a.X / b, a.Y / b, a.Z / b);

    internal RoundedVector3d Cross(RoundedVector3d b) => new(Y * b.Z - Z * b.Y, Z * b.X - X * b.Z, X * b.Y - Y * b.X);

    internal RoundedInterval Dot(RoundedVector3d b) => X * b.X + Y * b.Y + Z * b.Z;

    internal RoundedInterval Length()
    {
        var square = LengthSquared();
        return square == default
            ? default
            : new(Math.Max(0, Math.BitDecrement(Math.Sqrt(Math.Max(0, square.Low)))), Math.BitIncrement(Math.Sqrt(square.High)));
    }

    internal RoundedInterval ScaledLength()
    {
        if (!IsFinite)
            return new(0, double.PositiveInfinity);
        var scale = Math.Max(X.Magnitude, Math.Max(Y.Magnitude, Z.Magnitude));
        if (scale == 0)
            return default;
        // Normalize before squaring so the enclosure retains very small and very large vectors.
        RoundedVector3d normalized = new(X.TightDivide(scale), Y.TightDivide(scale), Z.TightDivide(scale));
        return normalized.Length().TightMultiply(scale);
    }

    internal RoundedInterval LengthSquared()
    {
        return Square(X) + Square(Y) + Square(Z);

        static RoundedInterval Square(RoundedInterval range) => range == default ? default : range.Square();
    }
}
