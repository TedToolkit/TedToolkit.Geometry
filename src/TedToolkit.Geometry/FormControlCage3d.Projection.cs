// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/form_cage/projection.rs.

namespace TedToolkit.Geometry;

/// <summary>The geometric target for cage control projection.</summary>
public enum FormCageProjection
{
    /// <summary>A line given by its direction.</summary>
    Line,
    /// <summary>A plane given by its normal.</summary>
    Plane,
}

public sealed partial class FormControlCage3d
{
    /// <summary>Projects selected controls onto an authored or least-squares line or plane.</summary>
    /// <param name="points">The selected editable controls. A line needs at least two and a plane needs at least three.</param>
    /// <param name="projection">The target type.</param>
    /// <param name="projected">The projected controls in selection order, or an empty array on failure.</param>
    /// <param name="direction">An explicit line direction or plane normal. Null fits a unique principal axis from the controls.</param>
    /// <param name="origin">A point on the target. Null uses the centroid of the selection.</param>
    /// <returns>True when a target is defined and every projected control stays within the editable range.</returns>
    public static bool TryProjectControls(ReadOnlySpan<Point3d> points, FormCageProjection projection, out Point3d[] projected,
        Vector3d? direction = null, Point3d? origin = null)
    {
        projected = [];
        if (projection is not (FormCageProjection.Line or FormCageProjection.Plane) ||
            points.Length < (projection == FormCageProjection.Line ? 2 : 3) || points.Length > MaximumControls ||
            (origin is { } authoredOrigin && !IsEditablePoint(authoredOrigin)))
            return false;
        foreach (var point in points)
            if (!IsEditablePoint(point))
                return false;
        if (!PointSetFitting.TryGetCentroid(points, out var center))
            return false;
        Vector3d axis;
        if (direction is { } authoredDirection
                ? !TryCageDirection(authoredDirection, out axis)
                : !TryFitPrincipalAxis(points, center, projection, out axis))
            return false;
        var anchor = origin ?? center;
        var result = new Point3d[points.Length];
        for (var i = 0; i < points.Length; i++)
        {
            var height = points[i].OffsetFrom(anchor).Dot(axis);
            result[i] = projection == FormCageProjection.Line ? anchor.Along(axis, height) : points[i].Along(axis, -height);
            if (!IsEditablePoint(result[i]))
                return false;
        }
        projected = result;
        return true;
    }

    private static bool TryFitPrincipalAxis(ReadOnlySpan<Point3d> points, Point3d center, FormCageProjection projection,
        out Vector3d axis)
    {
        axis = default;
        var scale = 0d;
        foreach (var point in points)
            scale = Math.Max(scale, point.OffsetFrom(center).Length);
        if (scale < 1e-10)
            return false;
        var xx = 0d;
        var xy = 0d;
        var xz = 0d;
        var yy = 0d;
        var yz = 0d;
        var zz = 0d;
        foreach (var point in points)
        {
            var (x, y, z) = point.OffsetFrom(center).Divide(scale);
            xx += x * x / points.Length;
            xy += x * y / points.Length;
            xz += x * z / points.Length;
            yy += y * y / points.Length;
            yz += y * z / points.Length;
            zz += z * z / points.Length;
        }
        var scatter = new DenseMatrix(3, 3, [xx, xy, xz, xy, yy, yz, xz, yz, zz]);
        Span<double> values = stackalloc double[3];
        Span<Vector3d> vectors = stackalloc Vector3d[3];
        if (!scatter.TryGetEigenvectors3x3(values, vectors))
            return false;
        var line = projection == FormCageProjection.Line;
        var gap = line ? values[2] - values[1] : values[1] - values[0];
        return Math.Abs(gap) >= 1e-10 * Math.Max(Math.Abs(values[2]), 1e-14) &&
            TryCageDirection(vectors[line ? 2 : 0], out axis);
    }
}
