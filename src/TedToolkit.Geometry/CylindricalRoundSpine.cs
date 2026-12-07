// Adapts plane/cylinder and cylinder/cylinder straight-spine classification in SolidCore's blend/fillet_exact.rs. See NOTICE.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

internal static class CylindricalRoundSpine
{
    internal readonly record struct Geometry(Point3d Origin, ParameterInterval Domain, Vector Axis, Vector Guide,
        Interval Projection, Vector BasePoint, Vector Direction, Vector Side, Interval FirstRadius, Interval? SecondRadius,
        Vector OtherOrigin, Interval Separation, Interval PlaneStation, bool Swapped)
    {
        internal Vector Constrain(Vector value) => value - Axis * (value.Dot(Guide) / Projection);
        internal Vector Travel => Axis * (Guide.SquaredLength / Projection);
    }

    internal static Geometry? ReadGeometry(RollingBallSupport first, RollingBallSupport second, ICurve3d leader,
        ICurve2d firstSeed, ICurve2d secondSeed)
    {
        var swapped = first.Surface is not CylinderSurface3d;
        var primary = swapped ? second : first;
        var other = swapped ? first : second;
        var primarySeed = swapped ? secondSeed : firstSeed;
        var otherSeed = swapped ? firstSeed : secondSeed;
        if (primary.Surface is not CylinderSurface3d cylinder ||
            !PlanarBlendSpine.TryReadLeader(leader, out var start, out var end))
            return null;

        var axisDirection = cylinder.Frame.ZAxis;
        if (axisDirection == default)
            return null;
        var axis = Vector.From(axisDirection).Normalize();
        var guide = Vector.From(end) - Vector.From(start);
        var projection = axis.Dot(guide);
        if (!(projection.Low > 0 || projection.High < 0))
            return null;

        var cylinderOrigin = Vector.From(cylinder.Frame.Origin) - Vector.From(start);
        var basePoint = cylinderOrigin - axis * cylinderOrigin.Dot(axis);
        Vector direction;
        Vector otherOrigin;
        Interval? secondRadius;
        Interval separation;
        Interval planeStation;
        switch (other.Surface)
        {
            case PlanarSurface3d plane when ExactVectorAlignment.IsCoplanar(plane.AxisU, plane.AxisV, axisDirection):
                direction = Vector.From(plane.AxisU).Cross(Vector.From(plane.AxisV)).Normalize();
                otherOrigin = default;
                secondRadius = null;
                separation = default;
                planeStation = direction.Dot(Vector.From(plane.Origin) - Vector.From(start) - basePoint);
                break;
            case CylinderSurface3d secondCylinder when ExactVectorAlignment.IsParallel(axisDirection, secondCylinder.Frame.ZAxis):
                var delta = Vector.From(secondCylinder.Frame.Origin) - Vector.From(cylinder.Frame.Origin);
                otherOrigin = delta - axis * delta.Dot(axis);
                var separationSquared = otherOrigin.SquaredLength;
                if (!(separationSquared.Low > 0))
                    return null;
                secondRadius = secondCylinder.Radius;
                separation = Vector.SquareRoot(separationSquared);
                direction = otherOrigin / separation;
                planeStation = default;
                break;
            default:
                return null;
        }

        var side = axis.Cross(direction);
        var sign = ReadBranch(cylinder, primarySeed, side);
        if (sign == 0 || (other.Surface is CylinderSurface3d curved && ReadBranch(curved, otherSeed, side) != sign))
            return null;
        return new(start, new(leader.DomainStart, leader.DomainEnd), axis, guide, projection, basePoint, direction,
            side * sign, cylinder.Radius, secondRadius, otherOrigin, separation, planeStation, swapped);
    }

    internal static PlanarRoundChart? Create(RollingBallSupport first, RollingBallSupport second, ICurve3d leader,
        ICurve2d firstSeed, ICurve2d secondSeed, int order = 1, double? thumbweight = null)
    {
        if (ReadGeometry(first, second, leader, firstSeed, secondSeed) is not { } geometry)
            return null;
        var primary = geometry.Swapped ? second : first;
        var other = geometry.Swapped ? first : second;
        var offsetRadius = geometry.FirstRadius + primary.SignedOffset;
        var otherIsPlane = !geometry.SecondRadius.HasValue;
        var otherOffsetRadius = geometry.SecondRadius.GetValueOrDefault() + other.SignedOffset;
        if (!(offsetRadius.Low > 0) || (!otherIsPlane && !(otherOffsetRadius.Low > 0)))
            return null;
        var station = geometry.PlaneStation + other.SignedOffset;
        Interval stationRate = other.SignedOffset;
        Interval stationQuadratic = default;
        if (!otherIsPlane)
        {
            station = (offsetRadius.Square() - otherOffsetRadius.Square() + geometry.OtherOrigin.SquaredLength)
                / (2 * geometry.Separation);
            stationRate = (offsetRadius * primary.SignedOffset - otherOffsetRadius * other.SignedOffset) / geometry.Separation;
            if (Math.Abs(primary.SignedOffset) != Math.Abs(other.SignedOffset))
                stationQuadratic = (((Interval)primary.SignedOffset).Square() - ((Interval)other.SignedOffset).Square())
                    / (2 * geometry.Separation);
        }

        var heightSquared = offsetRadius.Square() - station.Square();
        if (!(heightSquared.Low > 0 && double.IsFinite(heightSquared.High)))
            return null;
        var height = Vector.SquareRoot(heightSquared);
        var offset = geometry.Direction * station + geometry.Side * height;
        var center = geometry.Constrain(geometry.BasePoint + offset);
        var travel = geometry.Travel;
        var normalA = offset / offsetRadius;
        var normalB = otherIsPlane ? geometry.Direction : (offset - geometry.OtherOrigin) / otherOffsetRadius;
        var a = normalA * -primary.SignedOffset;
        var b = normalB * -other.SignedOffset;
        if (!center.IsFinite || !travel.IsFinite || !a.IsFinite || !b.IsFinite)
            return null;
        var spine = new PlanarBlendSpine(geometry.Origin, geometry.Domain, center, travel,
            geometry.Swapped ? b : a, geometry.Swapped ? a : b, default);
        if (order == 0)
            return PlanarRoundChart.CreateChord(spine.Origin, spine.LeaderDomain, center + spine.FirstRadius,
                center + spine.SecondRadius, travel);
        if (order == 1)
            return PlanarRoundChart.CreateCircular(spine, Math.Abs(first.SignedOffset), Math.Abs(second.SignedOffset));

        // Expand the offset intersection about the authored radius multiplier of one.
        // Recover the height coefficients by matching the square term by term.
        Span<Interval> heightSquare = [heightSquared,
            2 * (offsetRadius * primary.SignedOffset - station * stationRate),
            ((Interval)primary.SignedOffset).Square() - stationRate.Square() - 2 * station * stationQuadratic,
            -2 * stationRate * stationQuadratic, -1 * stationQuadratic * stationQuadratic];
        Span<Interval> heights = stackalloc Interval[order + 1];
        Span<Vector> transverse = stackalloc Vector[order + 1];
        Span<Vector> centers = stackalloc Vector[order + 1];
        heights[0] = height;
        transverse[0] = offset;
        centers[0] = center;
        for (var degree = 1; degree <= order; degree++)
        {
            var remainder = heightSquare[degree];
            for (var i = 1; i < degree; i++)
                remainder -= heights[i] * heights[degree - i];
            heights[degree] = remainder / (2 * height);
            transverse[degree] = geometry.Side * heights[degree];
            if (degree == 1)
                transverse[degree] += geometry.Direction * stationRate;
            if (degree == 2)
                transverse[degree] += geometry.Direction * stationQuadratic;
            centers[degree] = geometry.Constrain(transverse[degree]);
        }

        Span<Vector> firstFoot = stackalloc Vector[order + 1];
        Span<Vector> secondFoot = stackalloc Vector[order + 1];
        ReadFootSeries(centers, transverse, normalA, offsetRadius, primary.SignedOffset, firstFoot);
        ReadFootSeries(centers, transverse, normalB, otherIsPlane ? null : otherOffsetRadius, other.SignedOffset, secondFoot);
        return geometry.Swapped
            ? PlanarRoundChart.CreateHighOrder(spine, order, thumbweight, secondFoot, firstFoot)
            : PlanarRoundChart.CreateHighOrder(spine, order, thumbweight, firstFoot, secondFoot);
    }

    private static void ReadFootSeries(ReadOnlySpan<Vector> centers, ReadOnlySpan<Vector> transverse, Vector normal,
        Interval? offsetRadius, double signedOffset, Span<Vector> foot)
    {
        foot[0] = centers[0] - normal * signedOffset;
        var previous = normal;
        for (var degree = 1; degree < foot.Length; degree++)
        {
            // The cylinder normal is the transverse displacement divided by the offset radius series.
            var increment = offsetRadius is { } radius ? (transverse[degree] - previous * signedOffset) / radius : default;
            foot[degree] = centers[degree] - (increment + previous) * signedOffset;
            previous = increment;
        }
        // The highest jet is intrinsic only in the support's normal direction.
        foot[^1] = normal * foot[^1].Dot(normal);
    }

    private static int ReadBranch(CylinderSurface3d cylinder, ICurve2d seed, Vector axis)
    {
        if (seed is not BSplineCurve2d spline)
            return 0;
        var angle = spline.ControlPoints[0].X;
        foreach (var point in spline.ControlPoints[1..])
            if (point.X != angle)
                return 0;
        var (sine, cosine) = Math.SinCos(angle);
        var seedDirection = Vector.From(cylinder.Frame.XAxis) * Interval.Outward(cosine, cosine)
            + Vector.From(cylinder.Frame.YAxis) * Interval.Outward(sine, sine);
        var dot = seedDirection.Dot(axis);
        const double ambiguity = 1e-12;
        return dot.Low > ambiguity ? 1 : dot.High < -ambiguity ? -1 : 0;
    }
}
