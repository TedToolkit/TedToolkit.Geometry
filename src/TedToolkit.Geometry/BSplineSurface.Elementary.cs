// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts corner_pts in nurbs/srf_common.rs and create_surface in primitive/api_surface_ops.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Builds a clamped bicubic surface from a rectangular control net.</summary>
    /// <param name="controlPoints">The finite controls, with V varying fastest.</param>
    /// <param name="countU">The number of controls in U, at least four.</param>
    /// <param name="countV">The number of controls in V, at least four.</param>
    /// <returns>A bicubic spline with uniformly spaced knots on the unit square.</returns>
    /// <exception cref="ArgumentException">The control net dimensions or coordinates are invalid.</exception>
    public static BSplineSurface CreateCubicFromControlPoints(ReadOnlySpan<Point3d> controlPoints, int countU, int countV)
    {
        ValidateGridSamples(controlPoints, countU, countV, minimumCount: 4);
        return new(3, 3, controlPoints, SplineKnots.CreateUniformClamped(countU, 3), SplineKnots.CreateUniformClamped(countV, 3));
    }

    /// <summary>Creates a bilinear surface on the unit square from its four corners.</summary>
    /// <param name="at00">The corner at U = 0, V = 0.</param>
    /// <param name="at10">The corner at U = 1, V = 0.</param>
    /// <param name="at01">The corner at U = 0, V = 1.</param>
    /// <param name="at11">The corner at U = 1, V = 1.</param>
    /// <returns>A polynomial surface of degree one in each parameter.</returns>
    /// <exception cref="ArgumentException">A corner has a nonfinite coordinate.</exception>
    public static BSplineSurface CreateBilinear(Point3d at00, Point3d at10, Point3d at01, Point3d at11) =>
        new(1, 1, [at00, at01, at10, at11], [0, 0, 1, 1], [0, 0, 1, 1]);
}
