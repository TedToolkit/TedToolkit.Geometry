// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the finite analytic and whole bilinear branches of Plane::coincidence_check in solidcore/src/surface/plane/p1.rs.

namespace TedToolkit.Geometry;

/// <summary>The native coincidence decision and its distance diagnostic.</summary>
/// <param name="AreCoincident">Whether the ordered patch comparison succeeded.</param>
/// <param name="MaximumDistance">The farthest tested projection gap for an overlap check, the last matching corner's
/// distance for a successful whole-patch check, or −1 when no distance is reported.</param>
public readonly record struct PlanePatchCoincidence(bool AreCoincident, double MaximumDistance);

public static partial class SurfaceIntersections
{
    private const double PlaneCoincidenceInteriorUvMargin = 1e-6;

    /// <summary>Checks two finite affine planes using the first patch as the reference.</summary>
    /// <param name="first">The reference plane.</param>
    /// <param name="firstDomain">A bounded UV rectangle of positive area on the reference plane.</param>
    /// <param name="second">The plane tested against the reference.</param>
    /// <param name="secondDomain">A bounded UV rectangle of positive area on the second plane.</param>
    /// <param name="distanceTolerance">The finite nonnegative model-space tolerance.</param>
    /// <param name="wholeSurface">When true, every corner of the reference needs a matching corner on the second patch.
    /// Otherwise the check looks for overlap using projected corners, clipped edges, and the reference midpoint.</param>
    /// <returns>The ordered coincidence decision and the measured distance diagnostic.</returns>
    /// <remarks>The first patch sets the support angle limit. The overlap check uses a fixed interior margin in UV
    /// and compares the fraction of a clipped edge with the supplied tolerance. Distinct patches require a positive tolerance.</remarks>
    /// <exception cref="ArgumentNullException">Either plane is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A rectangle or the tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A projection or distance exceeds the finite coordinate range.</exception>
    public static PlanePatchCoincidence CheckPlanePatchCoincidence(PlanarSurface3d first, Bounds2d firstDomain,
        PlanarSurface3d second, Bounds2d secondDomain, double distanceTolerance, bool wholeSurface = false)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        if (!(distanceTolerance >= 0 && double.IsFinite(distanceTolerance)))
            throw new ArgumentOutOfRangeException(nameof(distanceTolerance));
        if (!firstDomain.IsBounded)
            throw new ArgumentOutOfRangeException(nameof(firstDomain));
        if (!secondDomain.IsBounded)
            throw new ArgumentOutOfRangeException(nameof(secondDomain));
        ValidatePlaneRectangle(firstDomain, nameof(firstDomain));
        ValidatePlaneRectangle(secondDomain, nameof(secondDomain));
        if (ReferenceEquals(first, second) && firstDomain == secondDomain)
            return new(true, 0);

        var diagonal = double.Hypot(first.AxisU.Length * firstDomain.Width, first.AxisV.Length * firstDomain.Height);
        if (!(diagonal > 0 && double.IsFinite(diagonal)))
            throw new ArithmeticException("The reference plane patch diagonal exceeds the finite coordinate range.");
        var normal = first.Normal;
        var angle = ReadPlaneCoincidenceAngle(normal, second.Normal);
        var angleToleranceDegrees = distanceTolerance / diagonal * (180 / Math.PI);
        if (!(angle < angleToleranceDegrees * (Math.PI / 180)))
            return new(false, -1);
        var separation = Math.Abs(second.Origin.OffsetFrom(first.Origin).Dot(normal));
        if (!double.IsFinite(separation))
            throw new ArithmeticException("The plane origin gap exceeds the finite coordinate range.");
        if (separation > distanceTolerance)
            return new(false, -1);

        return wholeSurface ? CheckWholePlanePatch(first, firstDomain, second, secondDomain, distanceTolerance)
            : CheckPlanePatchOverlap(first, firstDomain, second, secondDomain, distanceTolerance);
    }

    /// <summary>Checks whole-patch coincidence between a plane and an exactly planar bilinear spline.</summary>
    /// <param name="first">The reference plane.</param>
    /// <param name="firstDomain">A bounded UV rectangle of positive area on the reference plane.</param>
    /// <param name="second">The candidate spline, compared over its full active domain.</param>
    /// <param name="distanceTolerance">The finite nonnegative model-space tolerance.</param>
    /// <param name="coincidence">The ordered corner comparison and its distance diagnostic.</param>
    /// <returns>True when the second surface has a proved planar bilinear chart and the comparison was made.</returns>
    /// <remarks>The proof requires a clamped 2 by 2 control net whose corners form a strictly convex planar quadrilateral.
    /// Positive rational weights preserve that planar image. Each reference corner can match any spline corner.
    /// A zero tolerance fails the spline planarity test.</remarks>
    /// <exception cref="ArgumentNullException">Either surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The reference rectangle or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A corner position or distance exceeds the finite coordinate range.</exception>
    public static bool TryCheckWholePlanePatchCoincidence(PlanarSurface3d first, Bounds2d firstDomain,
        BSplineSurface second, double distanceTolerance, out PlanePatchCoincidence coincidence)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        if (!(distanceTolerance >= 0 && double.IsFinite(distanceTolerance)))
            throw new ArgumentOutOfRangeException(nameof(distanceTolerance));
        if (!firstDomain.IsBounded)
            throw new ArgumentOutOfRangeException(nameof(firstDomain));
        ValidatePlaneRectangle(firstDomain, nameof(firstDomain));

        coincidence = new(false, -1);
        var secondDomain = second.ActiveSurfaceBounds;
        if (!secondDomain.IsBounded || !double.IsFinite(secondDomain.Width) || !double.IsFinite(secondDomain.Height) ||
            !HasExactPlanarBilinearPeer(second))
            return false;
        if (distanceTolerance > 0)
            coincidence = CheckWholePlanePatch(first, firstDomain, second, secondDomain, distanceTolerance);
        return true;
    }

    private static bool HasExactPlanarBilinearPeer(BSplineSurface surface)
    {
        if (surface is not { DegreeU: 1, DegreeV: 1 } || surface.ControlPoints is not [var p00, var p01, var p10, var p11] ||
            surface.KnotsU[0] != surface.DomainU.Start || surface.KnotsU[^1] != surface.DomainU.End ||
            surface.KnotsV[0] != surface.DomainV.Start || surface.KnotsV[^1] != surface.DomainV.End)
            return false;
        var u = p10.OffsetFrom(p00);
        var v = p01.OffsetFrom(p00);
        if (!u.IsFinite || !v.IsFinite || !HaveOffset(p00, p10, u) || !HaveOffset(p00, p01, v) ||
            ExactVectorAlignment.IsParallel(u, v))
            return false;
        if (HaveOffset(p01, p11, u))
            return true;

        var diagonal = p11.OffsetFrom(p00);
        if (!diagonal.IsFinite || !HaveOffset(p00, p11, diagonal) || !ExactVectorAlignment.IsCoplanar(u, v, diagonal))
            return false;

        // The four boundary turns must have the same strict sign in a nondegenerate parallel projection.
        var alongU = new RoundedVector3d(u);
        var alongV = new RoundedVector3d(v);
        var farCorner = new RoundedVector3d(diagonal);
        var firstTurn = alongU.Cross(alongV);
        var secondTurn = alongU.Cross(farCorner);
        var thirdTurn = (farCorner - alongU).Cross(alongV - farCorner);
        var lastTurn = farCorner.Cross(alongV);
        return SameStrictSign(firstTurn.X, secondTurn.X, thirdTurn.X, lastTurn.X) ||
            SameStrictSign(firstTurn.Y, secondTurn.Y, thirdTurn.Y, lastTurn.Y) ||
            SameStrictSign(firstTurn.Z, secondTurn.Z, thirdTurn.Z, lastTurn.Z);

        static bool HaveOffset(Point3d start, Point3d end, Vector3d offset) =>
            ExactVectorAlignment.HasExactOffset(start.X, end.X, offset.X) &&
            ExactVectorAlignment.HasExactOffset(start.Y, end.Y, offset.Y) &&
            ExactVectorAlignment.HasExactOffset(start.Z, end.Z, offset.Z);

        static bool SameStrictSign(RoundedInterval a, RoundedInterval b, RoundedInterval c, RoundedInterval d) =>
            a.Low > 0 && b.Low > 0 && c.Low > 0 && d.Low > 0 || a.High < 0 && b.High < 0 && c.High < 0 && d.High < 0;
    }

    private static PlanePatchCoincidence CheckWholePlanePatch(PlanarSurface3d first, Bounds2d firstDomain,
        ISurface3d second, Bounds2d secondDomain, double tolerance)
    {
        Span<Point3d> otherCorners = stackalloc Point3d[4];
        for (var i = 0; i < otherCorners.Length; i++)
            otherCorners[i] = ReadCoincidenceCorner(second, secondDomain, i);

        var distance = 0d;
        for (var i = 0; i < otherCorners.Length; i++)
        {
            var corner = ReadCoincidenceCorner(first, firstDomain, i);
            foreach (var peer in otherCorners)
            {
                distance = ReadPlaneCoincidenceDistance(corner, peer);
                if (distance <= tolerance)
                    break;
            }
            if (distance > tolerance)
                return new(false, -1);
        }
        return new(true, distance);
    }

    private static PlanePatchCoincidence CheckPlanePatchOverlap(PlanarSurface3d first, Bounds2d firstDomain,
        PlanarSurface3d second, Bounds2d secondDomain, double tolerance)
    {
        Span<Point2d> projected = stackalloc Point2d[4];
        var otherExtent = Bounds2d.Empty;
        var maximumDistance = -1d;
        for (var i = 0; i < projected.Length; i++)
        {
            // Walk around the second patch. Whole-patch matching uses a different corner order.
            var point = ReadCoincidenceCorner(second, secondDomain, i >= 2 ? 5 - i : i);
            var uv = first.GetParameters(point);
            var distance = ReadPlaneCoincidenceDistance(point, first.Evaluate(uv.X, uv.Y));
            maximumDistance = Math.Max(maximumDistance, distance);
            if (distance > tolerance)
                return new(false, maximumDistance);
            if (firstDomain.Contains(uv, -PlaneCoincidenceInteriorUvMargin))
                return new(true, maximumDistance);
            projected[i] = uv;
            otherExtent = otherExtent.Include(uv);
        }

        if (otherExtent.IsDisjointFrom(firstDomain, -PlaneCoincidenceInteriorUvMargin))
            return new(false, maximumDistance);
        var unit = new ParameterInterval(0, 1);
        for (var i = 0; i < projected.Length; i++)
        {
            var start = projected[i];
            var direction = projected[(i + 1) % projected.Length].OffsetFrom(start);
            if (firstDomain.TryIntersectLine(start, direction, out var line) && unit.TryIntersect(line, out var segment) &&
                segment.Length >= tolerance)
                return new(true, maximumDistance);
        }

        var middleUv = firstDomain.Evaluate(.5, .5);
        var middle = first.Evaluate(middleUv.X, middleUv.Y);
        var otherUv = second.GetParameters(middle);
        var middleDistance = ReadPlaneCoincidenceDistance(middle, second.Evaluate(otherUv.X, otherUv.Y));
        maximumDistance = Math.Max(maximumDistance, middleDistance);
        return new(middleDistance <= tolerance && secondDomain.Contains(otherUv, -PlaneCoincidenceInteriorUvMargin), maximumDistance);
    }

    private static Point3d ReadCoincidenceCorner(ISurface3d surface, Bounds2d domain, int index) =>
        surface.Evaluate(index < 2 ? domain.U.Min : domain.U.Max, (index & 1) == 0 ? domain.V.Min : domain.V.Max);

    private static double ReadPlaneCoincidenceDistance(Point3d first, Point3d second)
    {
        var distance = first.OffsetFrom(second).Length;
        return double.IsFinite(distance) ? distance : throw new ArithmeticException("The plane witness distance exceeds the finite coordinate range.");
    }

    private static double ReadPlaneCoincidenceAngle(Vector3d first, Vector3d second)
    {
        var dot = first.Dot(second);
        var square = dot * dot / first.LengthSquared / second.LengthSquared;
        var cosine = Math.CopySign(Math.Sqrt(square), dot);
        var sine = Math.Sqrt(first.Cross(second).LengthSquared / first.LengthSquared / second.LengthSquared);
        var angle = square < .81 ? Math.Acos(cosine) : cosine < 0 ? Math.PI - Math.Asin(sine) : Math.Asin(sine);
        return angle > Math.PI / 2 ? Math.PI - angle : angle;
    }
}
