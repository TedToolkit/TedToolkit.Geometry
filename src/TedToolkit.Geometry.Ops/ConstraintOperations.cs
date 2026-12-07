// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the operand dispatch and sketch-plane recipes in SolidCore solidcore-ops/src/constraint.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Evaluates spatial sketch constraints over typed operands or sketch-plane records.</summary>
public static class ConstraintOperations
{
    /// <summary>Writes the residuals for a point constrained to a line or a circle.</summary>
    /// <typeparam name="T">The scalar used for the values and optional derivatives.</typeparam>
    /// <param name="point">The point to constrain.</param>
    /// <param name="curve">Two points for an infinite line or three points for an oriented circle.</param>
    /// <param name="destination">Storage for three line residuals, two circle residuals, or one residual for malformed operands.</param>
    /// <returns>The number of residuals written.</returns>
    /// <remarks>Malformed operand counts write a single nonfinite residual for the caller's solver to reject.</remarks>
    /// <exception cref="ArgumentException">The destination is too short for the supplied operands.</exception>
    public static int WritePointOnCurveResiduals<T>(ConstraintVector3d<T> point, ReadOnlySpan<ConstraintVector3d<T>> curve,
        Span<T> destination) where T : struct, IConstraintScalar<T>
    {
        var count = curve.Length switch { 2 => 3, 3 => 2, _ => 1 };
        if (destination.Length < count)
            throw new ArgumentException("The destination is too short for the curve residuals.", nameof(destination));
        switch (curve)
        {
            case [var start, var end]:
                ConstraintGeometry3d.PointOnLine(point, start, end).CopyTo(destination);
                break;
            case [var first, var second, var third]:
                (destination[0], destination[1]) = ConstraintGeometry3d.PointOnCircle(point, first, second, third);
                break;
            default:
                destination[0] = T.Constant(double.NaN);
                break;
        }
        return count;
    }

    /// <summary>Maps a point from a saved sketch plane to model space.</summary>
    public static Point3d PlanePoint(SketchPlaneRecord plane, Point2d point) =>
        FrameConverter.ToKernel(plane).ToWorld(new Point3d(point.X, point.Y, 0));

    /// <summary>Returns the oriented normal of a saved sketch plane.</summary>
    public static Vector3d PlaneNormal(SketchPlaneRecord plane)
    {
        var frame = FrameConverter.ToKernel(plane);
        return frame.XAxis.Cross(frame.YAxis);
    }

    /// <summary>Reports whether two saved sketch planes lie on the same support, allowing either orientation.</summary>
    public static bool AreCoplanar(SketchPlaneRecord first, SketchPlaneRecord second) =>
        ConstraintGeometry3d.AreCoplanar(FrameConverter.ToKernel(first), FrameConverter.ToKernel(second));

    /// <summary>Returns three equally spaced points on a saved planar arc's circle, starting at the authored start.</summary>
    public static (Point3d First, Point3d Second, Point3d Third) ArcCirclePoints(Point2d center, Point2d start,
        SketchPlaneRecord plane) => ConstraintGeometry3d.ArcCirclePoints(center, start, FrameConverter.ToKernel(plane));
}
