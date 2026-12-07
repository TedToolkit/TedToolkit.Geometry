// Adapts the offset contact equations in SolidCore's blend/fillet_section/station.rs. See NOTICE.

using static TedToolkit.Geometry.CertifiedSplinePartials;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TrySolveSpineStation(RoundStationSupport first, RoundStationSupport second,
        CurveDerivatives3d guide, double tolerance, bool includeAcceleration, out RollingBallSpineSample sample,
        out Vector2d firstRate, out Vector2d secondRate, out Vector3d acceleration)
    {
        sample = default;
        firstRate = secondRate = default;
        acceleration = default;
        if (!guide.Position.IsFinite || !guide.FirstDerivative.TryNormalizeDirection(out var tangent))
            return false;

        Span<Vector3d> a = stackalloc Vector3d[StationCount];
        Span<Vector3d> b = stackalloc Vector3d[StationCount];
        Span<double> rates = stackalloc double[4];
        if (!TrySolveStationContacts(first, second, guide.Position, tangent, tolerance,
                includeAcceleration ? 3 : 2, a, b, out var firstUv, out var secondUv, out var system) ||
            !TrySolveStationRates(system, guide, tangent, default, default, rates, out var tangentRate))
            return false;

        var center = guide.Position.Along(system.First.Center, 1);
        var velocity = system.First.Apply(rates[0], rates[1]);
        var forward = velocity.TryNormalizeDirection(out var direction) && direction.Dot(tangent) > 1e-8;
        if (!center.IsFinite || !forward)
            return false;

        firstRate = new(rates[0], rates[1]);
        secondRate = new(rates[2], rates[3]);
        if (includeAcceleration)
        {
            if (guide.ThirdDerivative is not { IsFinite: true } jerk ||
                !TryReadOffsetAcceleration(a, rates[0], rates[1], first.Support.SignedOffset, 0, 0, out var firstAcceleration) ||
                !TryReadOffsetAcceleration(b, rates[2], rates[3], second.Support.SignedOffset, 0, 0, out var secondAcceleration))
                return false;
            var tangentAcceleration = ScaleStationTangentDerivative(guide.FirstDerivative, jerk);
            var planeAcceleration = firstAcceleration.Subtract(guide.SecondDerivative).Dot(tangent)
                + 2 * velocity.Subtract(guide.FirstDerivative).Dot(tangentRate)
                + system.First.Center.Dot(tangentAcceleration);
            if (!system.TrySolve(firstAcceleration.Subtract(secondAcceleration), planeAcceleration, rates))
                return false;
            acceleration = firstAcceleration.Add(system.First.Apply(rates[0], rates[1]));
            if (!acceleration.IsFinite)
                return false;
        }

        sample = new(center, velocity, SnapSpineBoundary(first, firstUv), a[0].AsPoint(),
            SnapSpineBoundary(second, secondUv), b[0].AsPoint());
        return true;
    }

    private static Point2d SnapSpineBoundary(RoundStationSupport support, Point2d uv)
    {
        if (support.Support.Surface is not BSplineSurface spline)
            return uv;
        var (u0, u1) = spline.DomainU;
        var (v0, v1) = spline.DomainV;
        return new(Snap(uv.X, u0, u1), Snap(uv.Y, v0, v1));

        static double Snap(double value, double lower, double upper)
        {
            var bound = Math.Clamp(value, lower, upper);
            var scale = Math.Max(Math.Abs(lower), Math.Abs(upper));
            var ulp = scale - Math.BitDecrement(scale);
            return Math.Abs(value - bound) <= 64 * ulp ? bound : value;
        }
    }
}
