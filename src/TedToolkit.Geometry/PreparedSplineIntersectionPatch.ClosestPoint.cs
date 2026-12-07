// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the bounded closest-point contract in ssi/src/surface3.rs.

namespace TedToolkit.Geometry;

/// <summary>The closest bounded spline witness and its regular surface normal.</summary>
/// <param name="SurfacePoint">The spatial witness, its original UV coordinates, and its distance to the query.</param>
/// <param name="Normal">The oriented unit normal from the first partials, or null at a singular witness.</param>
public readonly record struct SplinePatchClosestPoint(SurfacePointDrop SurfacePoint, Vector3d? Normal);

public sealed partial class PreparedSplineIntersectionPatch
{
    /// <summary>Finds the closest point in this patch's closed working rectangle.</summary>
    /// <param name="point">The finite point in model coordinates.</param>
    /// <param name="closest">The closest witness on success.</param>
    /// <param name="maximumDistance">The exclusive nonnegative distance cutoff. Positive infinity searches without a distance cutoff.</param>
    /// <param name="preferredParameters">An optional finite UV preference used to choose among equivalent closest solutions.</param>
    /// <returns>True when the closest distance is strictly less than <paramref name="maximumDistance"/>.</returns>
    /// <remarks>The normal uses the in-domain first partials at a boundary. At an interior knot it uses the right-hand side.</remarks>
    /// <exception cref="ArgumentException">The query or UV preference is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The cutoff is negative or NaN.</exception>
    /// <exception cref="ArithmeticException">The closest-point search cannot resolve the query in finite precision.</exception>
    public bool TryGetClosestPoint(Point3d point, out SplinePatchClosestPoint closest,
        double maximumDistance = double.PositiveInfinity, Point2d? preferredParameters = null)
    {
        closest = default;
        if (!Surface.TryGetClosestDrop(point, maximumDistance, preferredParameters, out var drop))
            return false;

        var uv = drop.Parameters;
        var bounds = Surface.ActiveSurfaceBounds;
        var width = Surface.ControlPointCountU;
        var height = Surface.ControlPointCountV;
        var pole = uv.X == bounds.Min.X && IsExactPole(SurfaceBoundarySides.MinimumU, 0, 1, height) ||
            uv.X == bounds.Max.X && IsExactPole(SurfaceBoundarySides.MaximumU, (width - 1) * height, 1, height) ||
            uv.Y == bounds.Min.Y && IsExactPole(SurfaceBoundarySides.MinimumV, 0, height, width) ||
            uv.Y == bounds.Max.Y && IsExactPole(SurfaceBoundarySides.MaximumV, height - 1, height, width);
        Vector3d? normal = null;
        if (!pole)
        {
            var (_, du, dv) = Surface.EvaluateWithDerivatives(uv.X, uv.Y);
            if (du.TryNormalizeDirection(out var u) && dv.TryNormalizeDirection(out var v) &&
                u.Cross(v).TryNormalizeDirection(out var direction))
                normal = direction;
        }
        closest = new(drop, normal);
        return true;

        bool IsExactPole(SurfaceBoundarySides side, int start, int stride, int count)
        {
            if ((CollapsedSides & side) == 0)
                return false;
            var controls = Surface.ControlPoints;
            for (var i = 1; i < count; i++)
                if (controls[start + i * stride] != controls[start])
                    return false;
            return true;
        }
    }
}
