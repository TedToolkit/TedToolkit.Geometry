// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the sketch circle, plane and corner constructions in SolidCore eval/constraint.rs.

namespace TedToolkit.Geometry;

/// <summary>Classifies the outcome of rounding the common corner of two segments.</summary>
public enum CornerRoundFailure
{
    /// <summary>The construction succeeded.</summary>
    None,
    /// <summary>A segment has no usable direction.</summary>
    NoLength,
    /// <summary>The two segments continue each other in a straight line.</summary>
    Straight,
    /// <summary>The directions overlap to within the angular tolerance.</summary>
    Overlapping,
    /// <summary>The radius is invalid or the resulting arc cannot be represented.</summary>
    OutOfRange,
}

public static partial class ConstraintGeometry3d
{
    /// <summary>Returns three points spaced a third of a turn apart around a circle.</summary>
    /// <param name="center">The circle center in model space.</param>
    /// <param name="xAxis">The unit circle reference direction.</param>
    /// <param name="yAxis">The perpendicular unit direction defining positive rotation.</param>
    /// <param name="radius">The circle radius in model units.</param>
    /// <param name="startAngle">The angle of the first point in radians from the X axis toward the Y axis.</param>
    public static (Point3d First, Point3d Second, Point3d Third) CirclePoints(Point3d center, Vector3d xAxis,
        Vector3d yAxis, double radius, double startAngle)
    {
        return (Evaluate(startAngle), Evaluate(startAngle + Math.Tau / 3), Evaluate(startAngle + 2 * Math.Tau / 3));

        Point3d Evaluate(double angle) => center.Along(xAxis, radius * Math.Cos(angle)).Along(yAxis, radius * Math.Sin(angle));
    }

    /// <summary>Returns three equally spaced points on the circle of a planar arc, starting at the authored start.</summary>
    /// <param name="center">The arc center in the plane's coordinates.</param>
    /// <param name="start">The arc start in the same plane.</param>
    /// <param name="plane">The plane frame mapping the points into model space.</param>
    /// <remarks>Coincident center and start produce three copies of the center.</remarks>
    public static (Point3d First, Point3d Second, Point3d Third) ArcCirclePoints(Point2d center, Point2d start, Frame3d plane)
    {
        var offset = start.OffsetFrom(center);
        return CirclePoints(plane.ToWorld(new Point3d(center.X, center.Y, 0)), plane.XAxis, plane.YAxis,
            Math.Sqrt(offset.X * offset.X + offset.Y * offset.Y), Math.Atan2(offset.Y, offset.X));
    }

    /// <summary>Reports whether two plane frames lie on the same support, allowing either orientation.</summary>
    /// <param name="first">The first plane frame.</param>
    /// <param name="second">The second plane frame.</param>
    /// <returns>Whether the sine between the normals is less than 1e-9 and the height difference is at most 1e-6 model units.</returns>
    public static bool AreCoplanar(Frame3d first, Frame3d second)
    {
        var a = first.XAxis.Cross(first.YAxis);
        var b = second.XAxis.Cross(second.YAxis);
        return a.Cross(b).Length < 1e-9 && Math.Abs(first.Origin.GetSignedProjection(second.Origin, b)) <= 1e-6;
    }

    /// <summary>Constructs an arc of the supplied radius tangent to the two rays from a common corner.</summary>
    /// <param name="corner">The common vertex.</param>
    /// <param name="first">A point on the first ray.</param>
    /// <param name="second">A point on the second ray.</param>
    /// <param name="radius">The positive finite arc radius in model units.</param>
    /// <param name="result">The two tangent points, the middle of the arc, and the equal setback on both rays on success.</param>
    /// <param name="failure">The reason the construction could not be performed, or <see cref="CornerRoundFailure.None"/>.</param>
    /// <returns>Whether the arc and setbacks were representable.</returns>
    /// <remarks>The requested radius can place the tangent points beyond the supplied ray points.</remarks>
    public static bool TryRoundCorner(Point3d corner, Point3d first, Point3d second, double radius,
        out (Point3d Start, Point3d Through, Point3d End, double Setback) result, out CornerRoundFailure failure)
    {
        result = default;
        var a = first.OffsetFrom(corner);
        var b = second.OffsetFrom(corner);
        var firstLength = Math.Sqrt(a.LengthSquared);
        var secondLength = Math.Sqrt(b.LengthSquared);
        if (!(firstLength > 1e-12 && secondLength > 1e-12 && double.IsFinite(firstLength) && double.IsFinite(secondLength)))
        {
            failure = CornerRoundFailure.NoLength;
            return false;
        }

        var u = a.Scale(1 / firstLength);
        var v = b.Scale(1 / secondLength);
        var angle = Math.Atan2(Math.Sqrt(u.Cross(v).LengthSquared), u.Dot(v));
        const double noCorner = 1e-6;
        if (angle > Math.PI - noCorner)
        {
            failure = CornerRoundFailure.Straight;
            return false;
        }
        if (angle < noCorner)
        {
            failure = CornerRoundFailure.Overlapping;
            return false;
        }
        failure = CornerRoundFailure.OutOfRange;
        if (!(radius > 0 && double.IsFinite(radius)))
            return false;

        var sum = u.Add(v);
        var bisector = sum.Scale(1 / Math.Sqrt(sum.LengthSquared));
        var half = angle * .5;
        var setback = radius / Math.Tan(half);
        var center = corner.Along(bisector, radius / Math.Sin(half));
        var start = corner.Along(u, setback);
        var through = center.Along(bisector, -radius);
        var end = corner.Along(v, setback);
        if (!(double.IsFinite(setback) && start.IsFinite && through.IsFinite && end.IsFinite))
            return false;

        failure = CornerRoundFailure.None;
        result = (start, through, end, setback);
        return true;
    }
}
