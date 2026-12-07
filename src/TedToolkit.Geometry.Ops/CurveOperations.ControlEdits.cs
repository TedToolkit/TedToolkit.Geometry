// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cv_curve, move_cv, and stretch_cvs in SolidCore's solidcore-ops/src/curve.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class CurveOperations
{
    /// <summary>Creates a portable clamped spline with uniformly spaced knots and the supplied controls.</summary>
    /// <param name="points">Two to 100,000 coordinates in control-polygon order.</param>
    /// <param name="degree">A requested degree from one through 17. The output degree is reduced if there are too few controls.</param>
    /// <returns>The spline on [0, 1].</returns>
    /// <exception cref="ArgumentException">The points, coordinate range, or degree are invalid.</exception>
    public static SplineCurveRecord CreateControlPointSpline(ReadOnlySpan<Coordinate3> points, int degree) =>
        (SplineCurveRecord)CurveConverter.ToRecord(BSplineCurve.CreateUniformFromControlPoints(ReadFitSamples(points, 2), degree));

    /// <summary>Moves a stored point of a polynomial spline or polyline.</summary>
    /// <param name="curve">The portable curve to edit.</param>
    /// <param name="index">The zero-based stored control or vertex index.</param>
    /// <param name="position">The new position, with coordinates between -1e9 and 1e9.</param>
    /// <returns>The edited record. Wrapped controls of a periodic spline move together.</returns>
    /// <exception cref="ArgumentException">The curve kind, index, or position is invalid.</exception>
    public static CurveRecord MoveControlPoint(CurveRecord curve, int index, Coordinate3 position)
    {
        var point = ReadFitPoint(position, nameof(position));
        var geometry = ReadControlPolygon(curve);
        return CurveConverter.ToRecord(geometry switch
        {
            BSplineCurve spline => spline.WithControlPoint(index, point),
            Polyline3d polyline => polyline.WithPoint(index, point),
            _ => throw new InvalidOperationException("Unsupported control geometry."),
        });
    }

    /// <summary>Stretches selected controls of a polynomial spline or polyline along their control polygon.</summary>
    /// <param name="curve">The portable curve to edit.</param>
    /// <param name="selected">The stored indices to move. Multiple copies of the same periodic point count once.</param>
    /// <param name="pivot">The reference control for the falloff.</param>
    /// <param name="handle">The control that receives the whole drag.</param>
    /// <param name="displacement">The finite movement of the handle.</param>
    /// <param name="mode">Linear falloff by polygon length, or uniform movement.</param>
    /// <param name="planeNormal">An optional normal. Movement is projected into its plane.</param>
    /// <returns>The edited curve record.</returns>
    /// <exception cref="ArgumentException">The curve, selection, drag, or resulting coordinates are invalid.</exception>
    public static CurveRecord StretchControlPoints(CurveRecord curve, ReadOnlySpan<int> selected, int pivot, int handle,
        Vector3d displacement, CurveControlStretch mode = CurveControlStretch.Linear, Vector3d? planeNormal = null)
    {
        var geometry = ReadControlPolygon(curve);
        var moved = CurveConverter.ToRecord(geometry switch
        {
            BSplineCurve spline => spline.StretchControlPoints(selected, pivot, handle, displacement, mode, planeNormal),
            Polyline3d polyline => polyline.StretchPoints(selected, pivot, handle, displacement, mode, planeNormal),
            _ => throw new InvalidOperationException("Unsupported control geometry."),
        });
        var points = moved is SplineCurveRecord controls ? controls.Controls.AsSpan() : ((PolylineRecord)moved).Points.AsSpan();
        foreach (var index in selected)
            _ = ReadFitPoint(points[index], nameof(displacement));
        return moved;
    }

    private static ICurve3d ReadControlPolygon(CurveRecord curve)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (curve is not (SplineCurveRecord { Weights.IsEmpty: true } or PolylineRecord))
            throw new ArgumentException("A polynomial spline or polyline is required.", nameof(curve));
        return CurveConverter.ToKernel(curve);
    }
}
