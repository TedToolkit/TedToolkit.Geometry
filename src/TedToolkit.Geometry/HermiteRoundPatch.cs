// Adapts the homogeneous Hermite rows of SolidCore's blend/fillet_section/{section,certificate}.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;
using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

internal static class HermiteRoundPatch
{
    internal static bool TryCreate(HomogeneousRoundSection start, HomogeneousRoundSection end, HomogeneousRoundSection enclosed,
        Interval width, double budget, [NotNullWhen(true)] out RoundedSplineControl[]? patch, out double error)
    {
        Span<HomogeneousTaylorControl> a = stackalloc HomogeneousTaylorControl[3];
        Span<HomogeneousTaylorControl> b = stackalloc HomogeneousTaylorControl[3];
        Span<HomogeneousTaylorControl> whole = stackalloc HomogeneousTaylorControl[3];
        start.CopyTo(a);
        end.CopyTo(b);
        enclosed.CopyTo(whole);
        return TryCreate(a, b, whole, width, budget, out patch, out error);
    }

    internal static bool TryCreate(ReadOnlySpan<HomogeneousTaylorControl> start, ReadOnlySpan<HomogeneousTaylorControl> end,
        ReadOnlySpan<HomogeneousTaylorControl> enclosed, Interval width, double budget,
        [NotNullWhen(true)] out RoundedSplineControl[]? patch, out double error, int continuity = 3)
    {
        patch = null;
        error = 0;
        var count = start.Length;
        var controls = new RoundedSplineControl[4 * count];
        var spaceRemainder = 0d;
        var weightRemainder = 0d;
        var minWeight = double.PositiveInfinity;
        for (var i = 0; i < count; i++)
        {
            controls[i] = start[i].Read(0);
            controls[count + i] = RoundedSplineControl.Add(controls[i], RoundedSplineControl.Scale(start[i].Read(1), width / 3));
            controls[3 * count + i] = end[i].Read(0);
            controls[2 * count + i] = RoundedSplineControl.Add(controls[3 * count + i],
                RoundedSplineControl.Scale(end[i].Read(1), (0 - width) / 3));
            var remainder = continuity switch
            {
                >= 3 => enclosed[i].Read(4),
                >= 1 => Center(enclosed[i].Read(2)),
                _ => Center(Hull(enclosed[i].Read(1), Hull(start[i].Read(1), end[i].Read(1)))),
            };
            spaceRemainder = Math.Max(spaceRemainder, Norm(remainder));
            weightRemainder = Math.Max(weightRemainder, remainder.Weight.Magnitude);
            minWeight = Math.Min(minWeight, enclosed[i].Weight[0].Low);
        }
        if (!(minWeight > 0))
            return false;

        var pointBound = 0d;
        foreach (var control in controls)
        {
            if (!(control.Weight.Low > 0 && double.IsFinite(control.Weight.High)))
                return false;
            pointBound = Math.Max(pointBound, (Norm(control) / (Interval)control.Weight.Low).High);
        }

        // On a smooth span the fourth Taylor coefficient multiplies the
        // squared product of the distances to the endpoints. At a C¹ join
        // the first derivative is Lipschitz with the enclosed piecewise
        // second derivative as its bound. Hermite interpolation reproduces
        // quadratics, so subtract the center of that derivative enclosure.
        // The resulting function differs from its secant by M*h²/8,
        // and its Hermite controls differ from the secant by at most M*h²/6.
        // M is twice the centered second Taylor coefficient.
        // At a C⁰ join, subtract an affine function and use the hull of
        // the first derivatives, including the two selected tangents.
        // The secant errors are then at most M*h/2 and 2*M*h/3.
        var maxHermiteFactor = continuity switch
        {
            >= 3 => width.Square().Square() / 16,
            >= 1 => width.Square() * 7 / 12,
            _ => (Interval)width.Magnitude * 7 / 6,
        };
        error = (maxHermiteFactor * (spaceRemainder + (Interval)pointBound * weightRemainder) / minWeight).High;
        if (!(error < budget))
            return false;
        patch = controls;
        return true;

        static double Norm(RoundedSplineControl control) => Vector.SquareRoot(new Vector(control.X, control.Y, control.Z).SquaredLength).High;

        static RoundedSplineControl Center(RoundedSplineControl value) =>
            new(value.X - Vector.Middle(value.X), value.Y - Vector.Middle(value.Y), value.Z - Vector.Middle(value.Z),
                value.Weight - Vector.Middle(value.Weight));

        static RoundedSplineControl Hull(RoundedSplineControl a, RoundedSplineControl b) =>
            new(a.X.Hull(b.X), a.Y.Hull(b.Y), a.Z.Hull(b.Z), a.Weight.Hull(b.Weight));
    }
}

internal readonly record struct HomogeneousRoundSection(IntervalTaylorVector First, IntervalTaylorVector Middle, IntervalTaylorVector Second, IntervalTaylor Weight)
{
    internal static bool TryCreateEnvelope(IntervalTaylorVector ball, IntervalTaylorVector first, IntervalTaylorVector second,
        IntervalTaylorVector radiusA, IntervalTaylorVector radiusB, out HomogeneousRoundSection section)
    {
        section = default;
        var velocity = ball.Derivative();
        var speedSquared = velocity.SquaredLength();
        if (!(speedSquared[0].Low > 0))
            return false;
        // The envelope section is in the plane normal to the center velocity.
        var shift = velocity * (radiusA.Dot(velocity) / speedSquared);
        var sum = radiusA + radiusB - shift * 2;
        var radiusSquared = (radiusA - shift).SquaredLength();
        if (!(radiusSquared[0].Low > 0))
            return false;
        var w2 = sum.SquaredLength() / (radiusSquared * 4);
        if (!(w2[0].Low > 0 && double.IsFinite(w2[0].High)))
            return false;
        var w = w2.Sqrt();
        section = new(first, (ball + shift) * w + sum / (w * 2), second, w);
        return true;
    }

    internal void CopyTo(Span<HomogeneousTaylorControl> destination)
    {
        destination[0] = new(First, (Interval)1);
        destination[1] = new(Middle, Weight);
        destination[2] = new(Second, (Interval)1);
    }
}

internal readonly record struct HomogeneousTaylorControl(IntervalTaylorVector Point, IntervalTaylor Weight)
{
    internal HomogeneousTaylorControl WithTangent(HomogeneousTaylorControl source)
    {
        var (x, y, z) = Point;
        var weight = Weight;
        x[1] = source.Point.X[1];
        y[1] = source.Point.Y[1];
        z[1] = source.Point.Z[1];
        weight[1] = source.Weight[1];
        return new(new(x, y, z), weight);
    }

    internal RoundedSplineControl Read(int derivative)
    {
        var value = Point.Read(derivative);
        return new(value.X, value.Y, value.Z, Weight[derivative]);
    }
}
