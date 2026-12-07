// Adapts the two-parameter Taylor series in SolidCore's blend/fillet_section/series.rs. See NOTICE.

using System.Runtime.CompilerServices;
using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

internal interface IContactSeries<T> where T : unmanaged, IContactSeries<T>
{
    Interval Constant { get; }
    T Sqrt();
    T Square();
    T WithConstant(Interval constant);
    T Hull(T other);
    T Lerp(T other, T parameter);
    static abstract T FromInterval(Interval value);
    static abstract T operator +(T a, T b);
    static abstract T operator -(T a, T b);
    static abstract T operator *(T a, T b);
    static abstract T operator /(T a, T b);
}

internal readonly record struct ContactSeriesVector<T>(T X, T Y, T Z) where T : unmanaged, IContactSeries<T>
{
    public static implicit operator ContactSeriesVector<T>(Vector value) =>
        new(T.FromInterval(value.X), T.FromInterval(value.Y), T.FromInterval(value.Z));

    internal Vector Constant => new(X.Constant, Y.Constant, Z.Constant);
    internal ContactSeriesVector<T> Hull(ContactSeriesVector<T> other) =>
        new(X.Hull(other.X), Y.Hull(other.Y), Z.Hull(other.Z));
    internal ContactSeriesVector<T> Lerp(ContactSeriesVector<T> other, T t) =>
        new(X.Lerp(other.X, t), Y.Lerp(other.Y, t), Z.Lerp(other.Z, t));
    internal T SquaredLength() => X.Square() + Y.Square() + Z.Square();
    internal ContactSeriesVector<T> Cross(ContactSeriesVector<T> other) =>
        new(Y * other.Z - Z * other.Y, Z * other.X - X * other.Z, X * other.Y - Y * other.X);

    public static ContactSeriesVector<T> operator +(ContactSeriesVector<T> a, ContactSeriesVector<T> b) =>
        new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static ContactSeriesVector<T> operator -(ContactSeriesVector<T> a, ContactSeriesVector<T> b) =>
        new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    public static ContactSeriesVector<T> operator *(ContactSeriesVector<T> a, T b) => new(a.X * b, a.Y * b, a.Z * b);
    public static ContactSeriesVector<T> operator /(ContactSeriesVector<T> a, T b) => new(a.X / b, a.Y / b, a.Z / b);
}

internal struct IntervalRadiusSeries : IContactSeries<IntervalRadiusSeries>
{
    [InlineArray(5)]
    private struct Coefficients
    {
        private IntervalTaylor _first;
    }

    private Coefficients _coefficients;
    private int _order;

    internal IntervalTaylor this[int index]
    {
        readonly get => _coefficients[index];
        set
        {
            _coefficients[index] = value;
            _order = Math.Max(_order, index);
        }
    }

    public readonly Interval Constant => this[0][0];

    public readonly IntervalRadiusSeries WithConstant(Interval constant)
    {
        var result = this;
        result[0] = this[0].WithConstant(constant);
        return result;
    }

    public readonly IntervalRadiusSeries Hull(IntervalRadiusSeries other)
    {
        var result = this;
        for (var i = 0; i <= Math.Max(_order, other._order); i++)
            result[i] = this[i].Hull(other[i]);
        return result;
    }

    public readonly IntervalRadiusSeries Lerp(IntervalRadiusSeries other, IntervalRadiusSeries parameter)
    {
        IntervalRadiusSeries result = default;
        var order = Math.Max(Math.Max(_order, other._order), parameter._order);
        for (var i = 0; i <= order; i++)
        {
            var coefficient = this[i].Lerp(other[i], parameter[0]);
            for (var j = 1; j <= Math.Min(i, parameter._order); j++)
                coefficient += (other[i - j] - this[i - j]) * parameter[j];
            result[i] = coefficient;
        }
        return result;
    }

    public static IntervalRadiusSeries FromInterval(Interval value) => FromStation(value);

    internal static IntervalRadiusSeries FromStation(IntervalTaylor value)
    {
        IntervalRadiusSeries series = default;
        series[0] = value;
        return series;
    }

    public readonly IntervalRadiusSeries Square()
    {
        var result = this * this;
        result[0] = this[0].Square();
        return result;
    }

    public readonly IntervalRadiusSeries Sqrt()
    {
        var result = FromStation(this[0].Sqrt());
        var divisor = result[0] * 2;
        for (var k = 1; k <= _order; k++)
        {
            var value = this[k];
            for (var j = 1; j < k; j++)
                value -= result[j] * result[k - j];
            result[k] = value / divisor;
        }
        return result;
    }

    public static IntervalRadiusSeries operator +(IntervalRadiusSeries a, IntervalRadiusSeries b)
    {
        var order = Math.Max(a._order, b._order);
        for (var i = 0; i <= order; i++)
            a[i] += b[i];
        return a;
    }

    public static IntervalRadiusSeries operator -(IntervalRadiusSeries a, IntervalRadiusSeries b)
    {
        var order = Math.Max(a._order, b._order);
        for (var i = 0; i <= order; i++)
            a[i] -= b[i];
        return a;
    }

    public static IntervalRadiusSeries operator *(IntervalRadiusSeries a, IntervalRadiusSeries b)
    {
        IntervalRadiusSeries result = default;
        for (var i = 0; i <= Math.Max(a._order, b._order); i++)
        {
            IntervalTaylor next = default;
            for (var j = Math.Max(0, i - b._order); j <= Math.Min(i, a._order); j++)
                next += a[j] * b[i - j];
            result[i] = next;
        }
        return result;
    }

    public static IntervalRadiusSeries operator /(IntervalRadiusSeries a, IntervalRadiusSeries b)
    {
        IntervalRadiusSeries result = default;
        for (var i = 0; i <= Math.Max(a._order, b._order); i++)
        {
            var value = a[i];
            for (var j = 1; j <= Math.Min(i, b._order); j++)
                value -= b[j] * result[i - j];
            result[i] = value / b[0];
        }
        return result;
    }
}
