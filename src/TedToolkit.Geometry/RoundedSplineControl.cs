using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal readonly record struct RoundedSplineControl(Interval X, Interval Y, Interval Z, Interval Weight)
    : ISplineControl<RoundedSplineControl>
{
    internal RoundedVector3d Project() => Weight == (Interval)1
        ? new(X, Y, Z)
        : new RoundedVector3d(X, Y, Z) / Weight;

    public static RoundedSplineControl Blend(RoundedSplineControl a, RoundedSplineControl b, double fraction) =>
        Blend(a, b, (Interval)fraction);

    public static RoundedSplineControl Blend(RoundedSplineControl a, RoundedSplineControl b, double parameter,
        double lower, double upper) =>
        parameter == lower ? a : parameter == upper ? b :
        Blend(a, b, ((Interval)parameter - lower) / ((Interval)upper - lower));

    internal static RoundedSplineControl Blend(RoundedSplineControl a, RoundedSplineControl b, Interval fraction) =>
        new(BlendComponent(a.X, b.X, fraction), BlendComponent(a.Y, b.Y, fraction),
            BlendComponent(a.Z, b.Z, fraction), BlendComponent(a.Weight, b.Weight, fraction));

    // A constant coordinate stays exact even when the interpolation fraction needed rounding.
    private static Interval BlendComponent(Interval a, Interval b, Interval fraction) =>
        a == b && a.Low == a.High ? a : a * (1 - fraction) + b * fraction;

    public static RoundedSplineControl Add(RoundedSplineControl a, RoundedSplineControl b) =>
        new(a.X + b.X, a.Y + b.Y, a.Z + b.Z, a.Weight + b.Weight);

    public static RoundedSplineControl Scale(RoundedSplineControl value, Interval factor) =>
        new(value.X * factor, value.Y * factor, value.Z * factor, value.Weight * factor);

    internal static bool TryMakeWeightsPositive(RoundedSplineControl[] controls)
    {
        if (controls.All(control => control.Weight.Low > 0))
            return true;
        if (!controls.All(control => control.Weight.High < 0))
            return false;
        for (var i = 0; i < controls.Length; i++)
        {
            var control = controls[i];
            controls[i] = new(Negate(control.X), Negate(control.Y), Negate(control.Z), Negate(control.Weight));
        }
        return true;

        static Interval Negate(Interval interval) => new(-interval.High, -interval.Low);
    }
}
