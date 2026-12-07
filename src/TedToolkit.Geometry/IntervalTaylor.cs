// Adapts rounded coefficient recurrences in SolidCore's blend/fillet_section/series.rs. See NOTICE.

using System.Runtime.CompilerServices;
using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

internal readonly record struct IntervalTaylorVector(IntervalTaylor X, IntervalTaylor Y, IntervalTaylor Z)
{
    internal Vector Read(int derivative) => new(X[derivative], Y[derivative], Z[derivative]);
    internal IntervalTaylorVector Derivative() => new(X.Derivative(), Y.Derivative(), Z.Derivative());
    internal IntervalTaylor SquaredLength() => X.Square() + Y.Square() + Z.Square();
    internal IntervalTaylorVector Cross(IntervalTaylorVector other) =>
        new(Y * other.Z - Z * other.Y, Z * other.X - X * other.Z, X * other.Y - Y * other.X);
    internal IntervalTaylor Dot(IntervalTaylorVector other) => X * other.X + Y * other.Y + Z * other.Z;
    public static implicit operator IntervalTaylorVector(Vector value) => new(value.X, value.Y, value.Z);
    public static IntervalTaylorVector operator +(IntervalTaylorVector a, IntervalTaylorVector b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static IntervalTaylorVector operator -(IntervalTaylorVector a, IntervalTaylorVector b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    public static IntervalTaylorVector operator *(IntervalTaylorVector a, IntervalTaylor b) => new(a.X * b, a.Y * b, a.Z * b);
    public static IntervalTaylorVector operator *(IntervalTaylorVector a, Interval b) => new(a.X * b, a.Y * b, a.Z * b);
    public static IntervalTaylorVector operator /(IntervalTaylorVector a, IntervalTaylor b) => new(a.X / b, a.Y / b, a.Z / b);
}

internal struct IntervalTaylor : IContactSeries<IntervalTaylor>
{
    // The touch circle needs the ball's fifth derivative and the leader tangent's fifth derivative.
    internal const int Count = 7;

    [InlineArray(Count)]
    private struct Coefficients
    {
        private Interval _first;
    }

    private Coefficients _coefficients;

    Interval IContactSeries<IntervalTaylor>.Constant => this[0];
    IntervalTaylor IContactSeries<IntervalTaylor>.Sqrt() => Sqrt();
    IntervalTaylor IContactSeries<IntervalTaylor>.Square() => Square();
    public static IntervalTaylor FromInterval(Interval value) => value;

    public readonly IntervalTaylor WithConstant(Interval constant)
    {
        var result = this;
        result[0] = constant;
        return result;
    }

    public readonly IntervalTaylor Hull(IntervalTaylor other)
    {
        var result = this;
        for (var i = 0; i < Count; i++)
            result[i] = this[i].Hull(other[i]);
        return result;
    }

    public readonly IntervalTaylor Lerp(IntervalTaylor other, IntervalTaylor parameter)
    {
        // The constant parameter appears as t and 1-t in the same term.
        // Evaluate its two endpoints to preserve that dependence and avoid
        // widening each Bézier row by treating both occurrences independently.
        var t = parameter[0];
        Interval lower = t.Low;
        Interval upper = t.High;
        var oneMinusLower = 1 - lower;
        var oneMinusUpper = 1 - upper;
        IntervalTaylor result = default;
        for (var i = 0; i < Count; i++)
        {
            var coefficient = oneMinusLower * this[i] + lower * other[i];
            if (lower != upper)
                coefficient = coefficient.Hull(oneMinusUpper * this[i] + upper * other[i]);
            for (var j = 1; j <= i; j++)
                coefficient += (other[i - j] - this[i - j]) * parameter[j];
            result[i] = coefficient;
        }
        return result;
    }

    internal Interval this[int index]
    {
        readonly get => _coefficients[index];
        set => _coefficients[index] = value;
    }

    internal readonly IntervalTaylor Derivative()
    {
        IntervalTaylor result = default;
        for (var i = 0; i < Count - 1; i++)
            result[i] = this[i + 1] * (i + 1);
        return result;
    }

    internal readonly IntervalTaylor Square()
    {
        var result = this * this;
        result[0] = this[0].Square();
        return result;
    }

    internal readonly bool TrySinCos(out IntervalTaylor sine, out IntervalTaylor cosine) =>
        TryAnglePair(hyperbolic: false, out sine, out cosine);

    internal readonly bool TrySinhCosh(out IntervalTaylor sine, out IntervalTaylor cosine) =>
        TryAnglePair(hyperbolic: true, out sine, out cosine);

    private readonly bool TryAnglePair(bool hyperbolic, out IntervalTaylor sine, out IntervalTaylor cosine)
    {
        sine = cosine = default;
        var ok = hyperbolic ? CertifiedCurveSegments.TrySinhCosh(this[0], out var pair) :
            CertifiedCurveSegments.TrySinCos(this[0], out pair);
        if (!ok)
            return false;
        sine[0] = pair.Sin;
        cosine[0] = pair.Cos;
        var sign = hyperbolic ? 1 : -1;
        for (var i = 1; i < Count; i++)
        {
            Interval s = default;
            Interval c = default;
            for (var j = 1; j <= i; j++)
            {
                var angleRate = this[j] * j;
                s += angleRate * cosine[i - j];
                c += angleRate * sine[i - j];
            }
            sine[i] = s / i;
            cosine[i] = c * sign / i;
        }
        return true;
    }

    internal readonly IntervalTaylor Sqrt()
    {
        IntervalTaylor result = Vector.SquareRoot(this[0]);
        for (var i = 1; i < Count; i++)
        {
            var value = this[i];
            for (var j = 1; j < i; j++)
                value -= result[j] * result[i - j];
            result[i] = value / (2 * result[0]);
        }
        return result;
    }

    public static implicit operator IntervalTaylor(Interval value)
    {
        var result = default(IntervalTaylor);
        result[0] = value;
        return result;
    }

    public static IntervalTaylor operator +(IntervalTaylor a, IntervalTaylor b)
    {
        for (var i = 0; i < Count; i++)
            a[i] += b[i];
        return a;
    }

    public static IntervalTaylor operator -(IntervalTaylor a, IntervalTaylor b)
    {
        for (var i = 0; i < Count; i++)
            a[i] -= b[i];
        return a;
    }

    public static IntervalTaylor operator *(IntervalTaylor a, IntervalTaylor b)
    {
        var result = default(IntervalTaylor);
        for (var i = 0; i < Count; i++)
        for (var j = 0; j <= i; j++)
            result[i] += a[j] * b[i - j];
        return result;
    }

    public static IntervalTaylor operator *(IntervalTaylor a, Interval b)
    {
        for (var i = 0; i < Count; i++)
            a[i] *= b;
        return a;
    }

    public static IntervalTaylor operator /(IntervalTaylor a, IntervalTaylor b)
    {
        var result = default(IntervalTaylor);
        for (var i = 0; i < Count; i++)
        {
            var value = a[i];
            for (var j = 1; j <= i; j++)
                value -= b[j] * result[i - j];
            result[i] = value / b[0];
        }
        return result;
    }

    public static IntervalTaylor operator /(IntervalTaylor a, Interval b)
    {
        for (var i = 0; i < Count; i++)
            a[i] /= b;
        return a;
    }
}
