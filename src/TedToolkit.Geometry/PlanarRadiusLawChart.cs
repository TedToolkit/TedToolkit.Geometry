// Adapts the moving circle in SolidCore's blend/fillet_section/definition.rs and its span certificate. See NOTICE.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;
using static TedToolkit.Geometry.RoundedBernstein;

namespace TedToolkit.Geometry;

internal sealed class PlanarRadiusLawChart(PlanarBlendSpine spine, ParameterInterval span, Interval[] radiusNumerator,
    Interval[] radiusDenominator) : RoundSpanChart
{
    internal override Point3d Origin => spine.Origin;
    internal override int Degree => 5 * (radiusNumerator.Length - 1) + 4;
    private readonly Interval[] _slopeNumerator = Subtract(Product(Differentiate(radiusNumerator, span), radiusDenominator),
        Product(radiusNumerator, Differentiate(radiusDenominator, span)));

    internal override bool TryPatch(Interval s0, Interval s1, double budget, out RoundSpanCertificate patch)
    {
        patch = default;
        var local0 = (s0 - span.Min) / ((Interval)span.Max - span.Min);
        var local1 = (s1 - span.Min) / ((Interval)span.Max - span.Min);
        var d = Restrict(radiusDenominator, local0, local1);
        var n = Restrict(radiusNumerator, local0, local1);
        var p = Restrict(_slopeNumerator, local0, local1);
        if (!(Minimum(d) > 0 && Minimum(n) > 0))
            return false;
        var d2 = Product(d, d);
        var q = Elevate(Product(p, p), 2);
        var guideWidth = (Interval)spine.LeaderDomain.Max - spine.LeaderDomain.Min;
        var axial = spine.Travel / guideWidth;
        var shift = spine.RadiusShift;
        var velocityX = Velocity(axial.X, shift.X);
        var velocityY = Velocity(axial.Y, shift.Y);
        var velocityZ = Velocity(axial.Z, shift.Z);
        var speedSquared = Add(Add(Product(velocityX, velocityX), Product(velocityY, velocityY)), Product(velocityZ, velocityZ));
        var sumRadii = spine.FirstRadius + spine.SecondRadius;
        var c = (sumRadii * .5).SquaredLength;
        // With V = M', the touch radius is r sqrt(1 - r'²/V²).
        // Clearing the denominator of V gives w² = (c S - P²)/(S - P²).
        var a = Subtract(Scale(speedSquared, c), q);
        var b = Subtract(speedSquared, q);
        var bMin = Minimum(b);
        var aMin = Minimum(a);
        if (!(aMin > 0 && bMin > 0))
            return false;
        var p0 = WeightAt(0, 1, out var dp0);
        var p1 = WeightAt(a.Length - 1, a.Length - 2, out var backRate);
        Interval[] weight = [p0, p0 + dp0 / 3, p1 + backRate / 3, p1];
        var pMin = Minimum(weight);
        if (!(pMin > 0) || !double.IsFinite(MaximumMagnitude(weight)))
            return false;
        var residual = Subtract(Elevate(a, 6), Product(b, Product(weight, weight)));
        var wLower = Vector.SquareRoot((Interval)aMin / MaximumMagnitude(b)).Low;
        if (!(wLower > 0))
            return false;
        var errorWeight = (Interval)MaximumMagnitude(residual) / ((Interval)bMin * (wLower + (Interval)pMin));
        // The distance from either rail to the tangent intersection is at most r/w.
        // For t in [0,1], the ratio of the middle to the sum of the endpoint basis
        // functions is at most one. This bounds the displacement from replacing w.
        var error = (errorWeight * ((Interval)MaximumMagnitude(n) / Minimum(d)) / wLower).High;
        if (!(error < budget))
            return false;

        var common = Product(d, a);
        var railW = Elevate(common, 4);
        var middleW = Elevate(Product(common, weight), 1);
        var unoffset = spine.Center - shift;
        var base0 = unoffset + axial * (s0 - spine.LeaderDomain.Min);
        var base1 = unoffset + axial * (s1 - spine.LeaderDomain.Min);
        var componentsX = Positions(base0.X, base1.X, shift.X, spine.FirstRadius.X, spine.SecondRadius.X, velocityX);
        var componentsY = Positions(base0.Y, base1.Y, shift.Y, spine.FirstRadius.Y, spine.SecondRadius.Y, velocityY);
        var componentsZ = Positions(base0.Z, base1.Z, shift.Z, spine.FirstRadius.Z, spine.SecondRadius.Z, velocityZ);
        var controls = new RoundedSplineControl[3 * (Degree + 1)];
        for (var i = 0; i <= Degree; i++)
        for (var j = 0; j < 3; j++)
            controls[3 * i + j] = new(componentsX[j][i], componentsY[j][i], componentsZ[j][i], j == 1 ? middleW[i] : railW[i]);
        patch = new(new(controls, error));
        return true;

        Interval[] Velocity(Interval axialComponent, Interval shiftComponent) =>
            Add(Scale(d2, axialComponent), Scale(Elevate(p, 1), shiftComponent));

        double WeightAt(int index, int next, out double slope)
        {
            var w = Vector.SquareRoot(a[index] / b[index]);
            var aRate = (a[next] - a[index]) * (a.Length - 1d);
            var bRate = (b[next] - b[index]) * (b.Length - 1d);
            slope = Vector.Middle((aRate - w.Square() * bRate) / (2 * w * b[index]));
            return Vector.Middle(w);
        }

        Interval[][] Positions(Interval start, Interval end, Interval k, Interval radialA, Interval radialB, Interval[] velocity)
        {
            var station = Product(d, [start, end]);
            var center = Add(station, Elevate(Scale(n, k), 1));
            var radius = Product(n, a);
            var baseNumerator = Product(center, a);
            // The Cartesian middle control is rational even though its weight is not.
            // Substituting the touch center into the tangent intersection cancels S.
            var middle = Add(Scale(b, (radialA + radialB) * .5), Scale(Elevate(Product(p, velocity), 1), 1 - c));
            var middleNumerator = Add(baseNumerator, Elevate(Product(n, middle), 1));
            return [Elevate(Add(baseNumerator, Elevate(Scale(radius, radialA), 1)), 3),
                Product(middleNumerator, weight),
                Elevate(Add(baseNumerator, Elevate(Scale(radius, radialB), 1)), 3)];
        }
    }

    private static Interval[] Elevate(Interval[] controls, int increase)
    {
        var one = new Interval[increase + 1];
        one.AsSpan().Fill(1);
        return Product(controls, one);
    }

    private static Interval[] Add(Interval[] a, Interval[] b) =>
        a.Select((value, i) => value + b[i]).ToArray();

    private static Interval[] Subtract(Interval[] a, Interval[] b) =>
        a.Select((value, i) => value - b[i]).ToArray();

    private static Interval[] Scale(Interval[] controls, Interval factor) =>
        Array.ConvertAll(controls, value => value * factor);

    private static double Minimum(Interval[] controls) => controls.Min(value => value.Low);

    private static double MaximumMagnitude(Interval[] controls) => controls.Max(value => value.Magnitude);
}
