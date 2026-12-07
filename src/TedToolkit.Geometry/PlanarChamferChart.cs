// Adapts the chord and contact equations in SolidCore's blend/fillet_section/{definition,station}.rs. See NOTICE.

using Interval = TedToolkit.Geometry.RoundedInterval;
using EnclosedVector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

internal readonly record struct PlanarChamferChart(Point3d Origin, ParameterInterval LeaderDomain,
    EnclosedVector FirstFoot, EnclosedVector Travel, EnclosedVector Chord)
{
    internal static PlanarChamferChart? Create(RollingBallSupport first, RollingBallSupport second, ICurve3d leader)
    {
        return PlanarBlendSpine.Create(first, second, leader) is { } spine
            ? new(spine.Origin, spine.LeaderDomain, spine.Center + spine.FirstRadius,
                spine.Travel, spine.SecondRadius - spine.FirstRadius)
            : null;
    }

    internal (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) Evaluate(double u, double v)
    {
        var parameter = (u - LeaderDomain.Min) / LeaderDomain.Length;
        var point = Origin.Along((FirstFoot + Travel * parameter + Chord * v).Midpoint, 1);
        var along = Travel.Midpoint.Divide(LeaderDomain.Length);
        var across = Chord.Midpoint;
        if (!point.IsFinite || !along.IsFinite || !across.IsFinite)
            throw new ArithmeticException("The planar chamfer exceeds the finite range.");
        return (point, along, across);
    }

    internal EnclosedVector Enclose(double u, double v, ProceduralBlendParameterMap map)
    {
        var (fraction, t) = PlanarBlendSpine.MapParameters(LeaderDomain, u, v, map);
        return FirstFoot + Travel * fraction + Chord * t;
    }

    internal PlanarRoundChart ToSplineChart() => PlanarRoundChart.CreateChord(Origin, LeaderDomain, FirstFoot,
        FirstFoot + Chord, Travel);
}

internal readonly record struct PlanarBlendSpine(Point3d Origin, ParameterInterval LeaderDomain,
    EnclosedVector Center, EnclosedVector Travel, EnclosedVector FirstRadius, EnclosedVector SecondRadius,
    EnclosedVector RadiusShift)
{
    internal static PlanarBlendSpine? Create(RollingBallSupport first, RollingBallSupport second, ICurve3d leader)
    {
        if (first.Surface is not PlanarSurface3d a || second.Surface is not PlanarSurface3d b)
            return null;

        if (!TryReadLeader(leader, out var start, out var end))
            return null;

        var direction = EnclosedVector.From(end) - EnclosedVector.From(start);
        var normalA = EnclosedVector.From(a.AxisU).Cross(EnclosedVector.From(a.AxisV)).Normalize();
        var normalB = EnclosedVector.From(b.AxisU).Cross(EnclosedVector.From(b.AxisV)).Normalize();
        var spine = normalA.Cross(normalB);
        var determinant = spine.Dot(direction);
        if (!double.IsFinite(determinant.Magnitude) || determinant.Low <= 0 && determinant.High >= 0)
            return null;

        // The common point lies on both offset planes and on the plane through
        // the leader normal to its direction. Solve in coordinates relative to start.
        var distanceA = normalA.Dot(EnclosedVector.From(a.Origin) - EnclosedVector.From(start)) + first.SignedOffset;
        var distanceB = normalB.Dot(EnclosedVector.From(b.Origin) - EnclosedVector.From(start)) + second.SignedOffset;
        var center = (normalB.Cross(direction) * distanceA + direction.Cross(normalA) * distanceB) / determinant;
        var travel = spine * (direction.Dot(direction) / determinant);
        var firstRadius = normalA * -first.SignedOffset;
        var secondRadius = normalB * -second.SignedOffset;
        var radiusShift = (normalB.Cross(direction) * first.SignedOffset + direction.Cross(normalA) * second.SignedOffset) /
            determinant;
        return center.IsFinite && travel.IsFinite && firstRadius.IsFinite && secondRadius.IsFinite
            ? new(start, new(leader.DomainStart, leader.DomainEnd), center, travel, firstRadius, secondRadius, radiusShift) : null;
    }

    internal static bool TryReadLeader(ICurve3d leader, out Point3d start, out Point3d end)
    {
        switch (leader)
        {
            case LineSegment3d segment:
                start = segment.Start;
                end = segment.End;
                return true;
            case BSplineCurve { Degree: 1 } spline when spline.Weights.IsEmpty && spline.ControlPoints.Length == 2:
                start = spline.ControlPoints[0];
                end = spline.ControlPoints[1];
                return true;
            default:
                start = end = default;
                return false;
        }
    }

    internal static (Interval Fraction, Interval Section) MapParameters(ParameterInterval domain,
        double u, double v, ProceduralBlendParameterMap map)
    {
        var (p, q) = map.SwapAxes ? (v, u) : (u, v);
        var s = (Interval)map.Offset.X + (Interval)map.Scale.X * p;
        var t = (Interval)map.Offset.Y + (Interval)map.Scale.Y * q;
        return ((s - domain.Min) / ((Interval)domain.Max - domain.Min), t);
    }

    internal readonly record struct EnclosedVector(Interval X, Interval Y, Interval Z)
    {
        internal static EnclosedVector From(Point3d value) => new(value.X, value.Y, value.Z);
        internal static EnclosedVector From(Vector3d value) => new(value.X, value.Y, value.Z);
        internal bool IsFinite => double.IsFinite(X.Magnitude) && double.IsFinite(Y.Magnitude) && double.IsFinite(Z.Magnitude);
        internal Vector3d Midpoint => new(Middle(X), Middle(Y), Middle(Z));
        internal Interval SquaredLength => X.Square() + Y.Square() + Z.Square();
        internal Interval Dot(EnclosedVector b) => X * b.X + Y * b.Y + Z * b.Z;
        internal EnclosedVector Cross(EnclosedVector b) => new(Y * b.Z - Z * b.Y, Z * b.X - X * b.Z, X * b.Y - Y * b.X);

        internal EnclosedVector Normalize()
        {
            var squared = SquaredLength;
            return this / SquareRoot(squared);
        }

        public static EnclosedVector operator +(EnclosedVector a, EnclosedVector b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
        public static EnclosedVector operator -(EnclosedVector a, EnclosedVector b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
        public static EnclosedVector operator *(EnclosedVector a, Interval b) => new(a.X * b, a.Y * b, a.Z * b);
        public static EnclosedVector operator /(EnclosedVector a, Interval b) => new(a.X / b, a.Y / b, a.Z / b);
        internal static Interval SquareRoot(Interval value) =>
            Interval.Outward(Math.Sqrt(Math.Max(0, value.Low)), Math.Sqrt(value.High));

        internal static double Middle(Interval value) => value.Low * .5 + value.High * .5;
    }
}
