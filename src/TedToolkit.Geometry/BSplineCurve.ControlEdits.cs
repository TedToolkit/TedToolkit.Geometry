// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the wrapped control rules in SolidCore's solidcore-ops/src/curve.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Creates a clamped spline on [0, 1] with uniformly spaced knots and the supplied control points.</summary>
    /// <param name="points">At least two finite control points in order.</param>
    /// <param name="degree">A degree from one through 17. It is reduced if there are too few controls.</param>
    /// <returns>The spline with the requested controls and the highest supported degree up to the request.</returns>
    /// <exception cref="ArgumentException">The points or degree are invalid.</exception>
    public static BSplineCurve CreateUniformFromControlPoints(ReadOnlySpan<Point3d> points, int degree)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(degree, 1);
        ArgumentOutOfRangeException.ThrowIfGreaterThan(degree, 17);
        if (points.Length < 2)
            throw new ArgumentException("At least two control points are required.", nameof(points));
        degree = Math.Min(degree, points.Length - 1);
        return new(degree, points, SplineKnots.CreateUniformClamped(points.Length, degree));
    }

    /// <summary>Moves a Cartesian control point, including its repeated copy at a periodic seam.</summary>
    /// <param name="index">The zero-based index in the stored control polygon.</param>
    /// <param name="position">The finite destination of the control point.</param>
    /// <returns>The edited spline with its original degree, parameterization, and weights.</returns>
    /// <exception cref="ArgumentException">The position or index is invalid.</exception>
    public BSplineCurve WithControlPoint(int index, Point3d position) =>
        WithEditedControls(CurveControlPolygon.Move(_controlPoints, index, position, ReadWrappedControlCount()));

    /// <summary>Stretches control points while keeping repeated controls together at a periodic seam.</summary>
    /// <param name="selected">Indices in the stored control polygon. Duplicate selections act once.</param>
    /// <param name="pivot">The reference control for the falloff.</param>
    /// <param name="handle">The control that receives the whole drag.</param>
    /// <param name="displacement">The finite movement of the handle.</param>
    /// <param name="mode">Whether to apply linear falloff or the whole displacement.</param>
    /// <param name="planeNormal">An optional finite nonzero plane normal used to project the displacement.</param>
    /// <returns>The edited spline with its original degree, parameterization, and weights.</returns>
    /// <exception cref="ArgumentException">An index, the drag, its plane, or the required polygon length is invalid.</exception>
    public BSplineCurve StretchControlPoints(ReadOnlySpan<int> selected, int pivot, int handle, Vector3d displacement,
        CurveControlStretch mode = CurveControlStretch.Linear, Vector3d? planeNormal = null) =>
        WithEditedControls(CurveControlPolygon.Stretch(_controlPoints, selected, pivot, handle,
            displacement, mode, planeNormal, ReadWrappedControlCount()));

    private int ReadWrappedControlCount()
    {
        var period = SplineKnots.GetKnotPeriod(_knots, Degree);
        if (period == 0 || !_controlPoints.AsSpan(0, Degree).SequenceEqual(_controlPoints.AsSpan(period, Degree)))
            return 0;
        return Weights.IsEmpty || _weights.AsSpan(0, Degree).SequenceEqual(_weights.AsSpan(period, Degree)) ? period : 0;
    }

    private BSplineCurve WithEditedControls(Point3d[] controls) => FromControlNet(Degree, controls, _knots, _weights);
}
