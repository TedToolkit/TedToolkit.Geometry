// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the ray proof arithmetic in cad-geom/src/interval.rs and ray_tensor.rs.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tess;

internal sealed partial class BrepAffineRaySceneFaceSource
{
    private readonly record struct I(double Low, double High)
    {
        internal static I Point(double value) => new(value, value);
        internal static I Half => Point(.5);
        internal static I Unit => new(0, 1);
        internal static I Whole => new(double.NegativeInfinity, double.PositiveInfinity);
        internal bool IsFinite => double.IsFinite(Low) && double.IsFinite(High) && Low <= High;
        internal bool IsZero => Low == 0 && High == 0;
        internal bool ContainsZero => Low <= 0 && 0 <= High;
        internal double Midpoint => Low * .5 + High * .5;
        internal double ClampedMidpoint => Math.Clamp(Midpoint, Low, High);
        internal double Magnitude => Math.Max(Math.Abs(Low), Math.Abs(High));
        internal BrepRaySceneInterval Scene => new(Low, High);

        private static I Outward(double low, double high) => double.IsFinite(low) && double.IsFinite(high) && low <= high
            ? new(Math.BitDecrement(low), Math.BitIncrement(high)) : Whole;

        private static I OutwardHull(double a, double b, double c, double d) =>
            double.IsFinite(a) && double.IsFinite(b) && double.IsFinite(c) && double.IsFinite(d)
                ? Outward(Math.Min(Math.Min(a, b), Math.Min(c, d)), Math.Max(Math.Max(a, b), Math.Max(c, d)))
                : Whole;

        public static I operator +(I a, I b) => a.IsZero ? b : b.IsZero ? a : Outward(a.Low + b.Low, a.High + b.High);
        public static I operator -(I a) => new(-a.High, -a.Low);
        public static I operator -(I a, I b) => a.IsFinite && a.Low == a.High && a == b ? default : a + -b;

        public static I operator *(I a, I b) =>
            !a.IsFinite || !b.IsFinite ? Whole : a.IsZero || b.IsZero ? default :
                OutwardHull(a.Low * b.Low, a.Low * b.High, a.High * b.Low, a.High * b.High);

        public static I operator /(I a, I b) =>
            !a.IsFinite || !b.IsFinite || b.ContainsZero ? Whole :
                b == Point(1) ? a : b == Point(-1) ? -a : a.IsZero ? default :
                    OutwardHull(a.Low / b.Low, a.Low / b.High, a.High / b.Low, a.High / b.High);

        internal I Scale(double factor) => factor == 1 ? this : factor == -1 ? -this : this * Point(factor);
        internal I Hull(I other) => new(Math.Min(Low, other.Low), Math.Max(High, other.High));
        internal bool Overlaps(I other) => Math.Max(Low, other.Low) <= Math.Min(High, other.High);
        internal I? Intersect(I other) => Overlaps(other) ? new I(Math.Max(Low, other.Low), Math.Min(High, other.High)) : null;

        internal I Blend(I other, I fraction)
        {
            if (fraction == Half && Low == High && other.Low == other.High)
            {
                var a = Low * .5;
                var b = other.Low * .5;
                if (a * 2 == Low && b * 2 == other.Low)
                {
                    var (middle, residual) = FloatingPointExpansion.AddWithResidual(a, b);
                    if (double.IsFinite(middle))
                    {
                        if (!double.IsFinite(residual))
                        {
                            var (larger, smaller) = Math.Abs(a) >= Math.Abs(b) ? (a, b) : (b, a);
                            residual = smaller - (middle - larger);
                        }
                        if (residual == 0)
                            return Point(middle);
                    }
                }
            }
            var low = Point(fraction.Low);
            var first = this * (Point(1) - low) + other * low;
            if (fraction.Low == fraction.High)
                return first;
            var high = Point(fraction.High);
            return first.Hull(this * (Point(1) - high) + other * high);
        }
    }

    private readonly record struct UvPoint(I U, I V)
    {
        internal bool IsFinite => U.IsFinite && V.IsFinite;
        internal static UvPoint At(Coordinate2 value) => new(I.Point(value.X), I.Point(value.Y));
        internal UvPoint Hull(UvPoint other) => new(U.Hull(other.U), V.Hull(other.V));
        internal bool Overlaps(UvPoint other) => U.Overlaps(other.U) && V.Overlaps(other.V);
        internal UvPoint Blend(UvPoint other, I fraction) => new(U.Blend(other.U, fraction), V.Blend(other.V, fraction));
    }

    private readonly record struct EnclosedPoint(I X, I Y, I Z)
    {
        internal bool IsFinite => X.IsFinite && Y.IsFinite && Z.IsFinite;
        internal static EnclosedPoint At(Coordinate3 point) => new(I.Point(point.X), I.Point(point.Y), I.Point(point.Z));
        internal static EnclosedPoint At(Point3d point) => new(I.Point(point.X), I.Point(point.Y), I.Point(point.Z));
        internal static EnclosedPoint At(Vector3d vector) => new(I.Point(vector.X), I.Point(vector.Y), I.Point(vector.Z));
        internal I this[int axis] => axis switch { 0 => X, 1 => Y, _ => Z };
        public static EnclosedPoint operator +(EnclosedPoint a, EnclosedPoint b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
        public static EnclosedPoint operator -(EnclosedPoint a, EnclosedPoint b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
        internal EnclosedPoint Scale(double factor) => new(X.Scale(factor), Y.Scale(factor), Z.Scale(factor));
        internal EnclosedPoint Multiply(I factor) => new(X * factor, Y * factor, Z * factor);
        internal EnclosedPoint Hull(EnclosedPoint other) => new(X.Hull(other.X), Y.Hull(other.Y), Z.Hull(other.Z));
        internal bool Overlaps(EnclosedPoint other) => X.Overlaps(other.X) && Y.Overlaps(other.Y) && Z.Overlaps(other.Z);
    }
}
