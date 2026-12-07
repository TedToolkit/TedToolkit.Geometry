// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface base tests 1–6 in surface/surface/assert_valid.rs.

namespace TedToolkit.Geometry;

/// <summary>Failed conditions on the natural geometry of a spline surface.</summary>
[Flags]
public enum SplineSurfaceGeometryIssues
{
    /// <summary>The geometry passed the checks.</summary>
    None = 0,
    /// <summary>At least one natural corner has nearly parallel nonzero partials.</summary>
    FlatCorner = 1,
    /// <summary>The control net meets the point degeneracy tolerance.</summary>
    PointSized = 2,
    /// <summary>The sampled partials meet the curve degeneracy test.</summary>
    CurveSized = 4,
    /// <summary>An interior knot line has less than G1 continuity.</summary>
    InteriorDiscontinuity = 8,
    /// <summary>A natural boundary is approximately singular without being an exact pole.</summary>
    ApproximatePole = 16,
    /// <summary>A pair of opposite natural boundaries overlaps on an open parameter axis.</summary>
    OverlappingOpenBoundaries = 32,
}

public sealed partial class BSplineSurface
{
    /// <summary>Checks the natural geometry of this spline surface.</summary>
    /// <param name="zoneTolerance">The finite, nonnegative surface zone in model units. Half this distance is used for approximate poles.</param>
    /// <param name="cancellationToken">Cancels between geometric checks and during the knot and control scans.</param>
    /// <returns>The combined corner, size, continuity, pole, and boundary findings.</returns>
    /// <remarks>The corner test uses half a degree. Opposite natural boundaries are compared at twice the
    /// default model zone when the axis is open and both boundaries are nondegenerate.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The surface zone is negative or nonfinite.</exception>
    /// <exception cref="ArithmeticException">A measurement exceeds the available precision.</exception>
    /// <exception cref="OperationCanceledException">The scan was canceled.</exception>
    public SplineSurfaceGeometryIssues CheckSurfaceGeometry(double zoneTolerance = SurfaceNeighborhoodTolerance,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        ValidatePoleTolerance(zoneTolerance, nameof(zoneTolerance));
        const double pointTolerance = 1e-4;
        const double flatCornerTolerance = Math.PI / 360;
        var issues = SplineSurfaceGeometryIssues.None;
        if (HasFlatCorners(flatCornerTolerance))
            issues |= SplineSurfaceGeometryIssues.FlatCorner;
        if (HasPointSizedControlNet(pointTolerance, cancellationToken))
            issues |= SplineSurfaceGeometryIssues.PointSized;
        var (_, curveSized) = CheckFaceSupportDegeneracy(ActiveSurfaceBounds, natural: true,
            DefaultDegeneracyTolerance, cancellationToken);
        if (curveSized)
            issues |= SplineSurfaceGeometryIssues.CurveSized;

        if (GetContinuityProfile(alongU: true, cancellationToken).Minimum < SurfaceContinuityLevel.G1 ||
            GetContinuityProfile(alongU: false, cancellationToken).Minimum < SurfaceContinuityLevel.G1)
            issues |= SplineSurfaceGeometryIssues.InteriorDiscontinuity;

        cancellationToken.ThrowIfCancellationRequested();
        var (exact, approximate) = ScanPoleSides(zoneTolerance / 2, null, includeNormals: false);
        if ((approximate & ~exact) != SurfaceBoundarySides.None)
            issues |= SplineSurfaceGeometryIssues.ApproximatePole;

        if (OpenBoundariesOverlap(SurfaceParameterAxis.U, cancellationToken) ||
            OpenBoundariesOverlap(SurfaceParameterAxis.V, cancellationToken))
            issues |= SplineSurfaceGeometryIssues.OverlappingOpenBoundaries;
        return issues;
    }

    private bool OpenBoundariesOverlap(SurfaceParameterAxis axis, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (IsClosed(axis))
            return false;
        var (first, second) = axis == SurfaceParameterAxis.U
            ? (CreateIsoCurveAtU(DomainU.Start), CreateIsoCurveAtU(DomainU.End))
            : (CreateIsoCurveAtV(DomainV.Start), CreateIsoCurveAtV(DomainV.End));
        if (IsPointSized(first) || IsPointSized(second))
            return false;
        return first.FindCoincidentSpans(second, new(first.DomainStart, first.DomainEnd),
            new(second.DomainStart, second.DomainEnd), 2 * SurfaceNeighborhoodTolerance).Length != 0;
    }
}
