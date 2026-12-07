// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts plane_assert_valid in surface/surface/assert_valid.rs.

namespace TedToolkit.Geometry;

/// <summary>Failed conditions on a plane rectangle or its spline representation.</summary>
[Flags]
public enum PlanarSurfaceGeometryIssues
{
    /// <summary>The requested checks passed.</summary>
    None = 0,
    /// <summary>The U rectangle width is nonfinite or no larger than the effective zero.</summary>
    InvalidURange = 1,
    /// <summary>The V rectangle width is nonfinite or no larger than the effective zero.</summary>
    InvalidVRange = 2,
    /// <summary>The spline and indexed plane rectangles differ.</summary>
    SplineDomain = 4,
    /// <summary>The length of the U displacement per parameter unit is invalid.</summary>
    InvalidUScale = 8,
    /// <summary>The length of the V displacement per parameter unit is invalid.</summary>
    InvalidVScale = 16,
    /// <summary>A spline corner differs from the affine point at the same parameters.</summary>
    SplineCorner = 32,
}

public sealed partial class PlanarSurface3d
{
    /// <summary>Checks the affine parameter rectangle and an optional corresponding spline.</summary>
    /// <param name="domain">The plane's rectangle in its original parameter units.</param>
    /// <param name="spline">A candidate spline expressed in the same chart.</param>
    /// <returns>The failed range, scale, and sampled equivalence checks.</returns>
    /// <remarks>Checks the spline's two diagonal corners with a coordinate-scaled tolerance. The affine
    /// axes can be skew. <see cref="Frame3d.CheckAxes()"/> checks orthogonality of placement axes.</remarks>
    /// <exception cref="ArithmeticException">A corner measurement exceeds the available precision.</exception>
    public PlanarSurfaceGeometryIssues CheckGeometry(Bounds2d domain, BSplineSurface? spline = null)
    {
        const double effectiveZero = 1e-12;
        var issues = PlanarSurfaceGeometryIssues.None;
        if (!IsPositiveRange(domain.Width))
            issues |= PlanarSurfaceGeometryIssues.InvalidURange;
        if (!IsPositiveRange(domain.Height))
            issues |= PlanarSurfaceGeometryIssues.InvalidVRange;
        if (!IsPositiveRange(AxisU.Length))
            issues |= PlanarSurfaceGeometryIssues.InvalidUScale;
        if (!IsPositiveRange(AxisV.Length))
            issues |= PlanarSurfaceGeometryIssues.InvalidVScale;
        if (spline is null)
            return issues;

        var bounds = spline.ActiveSurfaceBounds;
        if (!bounds.IsContainedBy(domain, effectiveZero) || !domain.IsContainedBy(bounds, effectiveZero))
            issues |= PlanarSurfaceGeometryIssues.SplineDomain;
        if (!Fits(bounds.Min) || !Fits(bounds.Max))
            issues |= PlanarSurfaceGeometryIssues.SplineCorner;
        return issues;

        bool Fits(Point2d uv)
        {
            var expected = Evaluate(uv.X, uv.Y);
            var gap = spline.Evaluate(uv.X, uv.Y).OffsetFrom(expected).Length;
            if (!double.IsFinite(gap))
                throw new ArithmeticException("The corner difference exceeds the finite range.");
            return gap < effectiveZero * (1 + expected.MaximumMagnitude);
        }

        static bool IsPositiveRange(double range) => range > effectiveZero && double.IsFinite(range);
    }
}
