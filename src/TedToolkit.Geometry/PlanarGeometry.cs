// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from the planar geometry routines in SmGeomUtility.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Operations on point and vector data in a plane.</summary>
public static partial class PlanarGeometry
{
    private const double EffectiveZero = 1e-12;
    private const double SquaredZero = 1e-24;

    /// <summary>Finds the center equidistant from three points in the plane.</summary>
    /// <returns>False when the points cannot define a finite unique circle.</returns>
    public static bool TryGetCircleCenter(Point2d first, Point2d second, Point2d third, out Point2d center)
    {
        center = default;
        if (!Circle3d.TryGetCircumcenter(new(first.X, first.Y, 0), new(second.X, second.Y, 0),
                new(third.X, third.Y, 0), out var spatialCenter, out _))
            return false;

        center = new(spatialCenter.X, spatialCenter.Y);
        return true;
    }

    /// <summary>Computes the signed area of a polygon projected onto the plane normal to the supplied vector.</summary>
    /// <remarks>The last vertex is connected to the first. A nonunit normal scales the signed area by its length.</remarks>
    public static double SignedPolygonArea(ReadOnlySpan<Point3d> vertices, Vector3d normal)
    {
        if (vertices.Length < 3)
            return 0;

        var origin = vertices[0];
        var previous = vertices[1].OffsetFrom(origin);
        var doubledArea = new CompensatedSum();
        for (var i = 2; i < vertices.Length; i++)
        {
            var current = vertices[i].OffsetFrom(origin);
            doubledArea.Add(previous.Cross(current).Dot(normal));
            previous = current;
        }
        var area = doubledArea.Value / 2;
        if (double.IsFinite(area) || !normal.IsFinite || !origin.IsFinite || !vertices[1].IsFinite)
            return area;

        // A projected area can be finite even when the edge offsets or unprojected products overflow.
        var anchor = ScaledVector3d.From(origin.OffsetFrom(default));
        var axis = ScaledVector3d.From(normal);
        var prior = ScaledVector3d.From(vertices[1].OffsetFrom(default)).Subtract(anchor);
        var scaledArea = default(ScaledNumber);
        for (var i = 2; i < vertices.Length; i++)
        {
            if (!vertices[i].IsFinite)
                return area;
            var current = ScaledVector3d.From(vertices[i].OffsetFrom(default)).Subtract(anchor);
            scaledArea = scaledArea.Add(prior.Cross(current).Dot(axis));
            prior = current;
        }
        return scaledArea.Multiply(ScaledNumber.From(.5)).ToDouble();
    }

    /// <summary>Finds the coefficients of a vector's orthogonal projection onto the span of two basis vectors.</summary>
    /// <returns>False for a singular basis or coefficients beyond the native conditioning limit.</returns>
    public static bool TryDecomposeVector(Vector3d uAxis, Vector3d vAxis, Vector3d vector, out Vector2d components)
    {
        components = default;
        var uSquared = uAxis.LengthSquared;
        var vSquared = vAxis.LengthSquared;
        var mutual = uAxis.Dot(vAxis);
        var determinant = uSquared * vSquared - mutual * mutual;
        var uProjection = uAxis.Dot(vector);
        var vProjection = vAxis.Dot(vector);
        var numeratorU = uProjection * vSquared - vProjection * mutual;
        var numeratorV = uSquared * vProjection - mutual * uProjection;

        if (determinant == 0 || !double.IsFinite(determinant) ||
            Math.Abs(determinant) < EffectiveZero * Math.Max(Math.Abs(numeratorU), Math.Abs(numeratorV)))
            return false;

        var u = numeratorU / determinant;
        var v = numeratorV / determinant;
        if (!double.IsFinite(u) || !double.IsFinite(v))
            return false;

        components = new(u, v);
        return true;
    }

    /// <summary>Finds the diagonals of a parallelogram using its two side directions and signed perpendicular offsets.</summary>
    /// <param name="baseDirection">The direction of the base.</param>
    /// <param name="sideDirection">The direction of the adjacent side.</param>
    /// <param name="height">The perpendicular distance between the bases.</param>
    /// <param name="width">The perpendicular distance between the sides.</param>
    /// <param name="fromBaseStart">The diagonal from the base start toward the opposite corner.</param>
    /// <param name="fromBaseEnd">The diagonal from the base end toward the opposite corner.</param>
    /// <returns>False for negligible, parallel, or antiparallel directions, or when a diagonal is non-finite.</returns>
    public static bool TryGetParallelogramDiagonals(Vector3d baseDirection, Vector3d sideDirection, double height, double width,
        out Vector3d fromBaseStart, out Vector3d fromBaseEnd)
    {
        fromBaseStart = fromBaseEnd = default;
        if (!baseDirection.TryUnitize(out var baseUnit) || !sideDirection.TryUnitize(out var sideUnit))
            return false;

        var sine = Math.Sqrt(baseUnit.Cross(sideUnit).LengthSquared);
        if (!(sine > 0))
            return false;

        var scaledBase = baseUnit.Scale(width / sine);
        var scaledSide = sideUnit.Scale(height / sine);
        var startDiagonal = scaledBase.Add(scaledSide);
        var endDiagonal = scaledSide.Subtract(scaledBase);
        if (!startDiagonal.IsFinite || !endDiagonal.IsFinite)
            return false;

        fromBaseStart = startDiagonal;
        fromBaseEnd = endDiagonal;
        return true;
    }

    /// <summary>Fits a frame with the supplied normal through the average of the points and bounds their plane projections.</summary>
    /// <param name="points">At least three finite points.</param>
    /// <param name="normal">The fixed plane normal.</param>
    /// <param name="frame">The frame whose X reference points from the first eligible sample toward the last sample.</param>
    /// <param name="bounds">The extent of the projected sample coordinates.</param>
    /// <param name="maximumGap">The largest sample displacement from the plane, with displacements within the native zero tolerance ignored.</param>
    /// <returns>False when the samples or normal cannot define the plane and finite bounds.</returns>
    public static bool TryGetPlaneBounds(ReadOnlySpan<Point3d> points, Vector3d normal, out Frame3d frame, out Bounds2d bounds,
        out double maximumGap)
    {
        frame = default;
        bounds = Bounds2d.Empty;
        maximumGap = 0;
        if (points.Length < 3 || !PointSetFitting.TryGetCentroid(points, out var center))
            return false;

        Vector3d xReference = default;
        foreach (var point in points)
        {
            var candidate = points[^1].OffsetFrom(point);
            if (candidate.LengthSquared > SquaredZero)
            {
                xReference = candidate;
                break;
            }
        }

        if (xReference == default || !Frame3d.TryCreateFromStep(center, normal, xReference, out var placement))
            return false;

        var extent = Bounds2d.Empty;
        var maxGap = 0.0;
        foreach (var point in points)
        {
            var uv = placement.DropToPlane(point);
            var residual = placement.EvaluatePlane(uv).OffsetFrom(point);
            var gap = Math.Sqrt(residual.LengthSquared);
            if (!double.IsFinite(gap))
                return false;

            extent = extent.Include(uv);
            if (gap > EffectiveZero)
                maxGap = Math.Max(maxGap, gap);
        }

        frame = placement;
        bounds = extent;
        maximumGap = maxGap;
        return true;
    }
}
