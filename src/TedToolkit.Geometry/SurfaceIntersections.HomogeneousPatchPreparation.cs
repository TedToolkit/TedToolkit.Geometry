// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's ssi/src/patch.rs::patch_with_exact for signed homogeneous sources.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    /// <summary>Prepares a homogeneous spline for surface intersection after proving that the restricted net has positive weights.</summary>
    /// <param name="surface">The spline, whose original homogeneous controls may have signed or zero weights.</param>
    /// <param name="domain">The positive-area working rectangle in the source chart, or null for the full active domain.</param>
    /// <returns>The positive-weight nominal chart and Bézier cells enclosed from the original homogeneous controls.</returns>
    /// <remarks>Restriction is performed in homogeneous coordinates before Cartesian projection. Every retained control weight
    /// must have a positive finite enclosure. The original chart and its exact applied domain are retained for intersection witnesses.</remarks>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The rectangle has no positive-area overlap with the active chart.</exception>
    /// <exception cref="ArithmeticException">The restricted net or an intersection cell cannot be represented with finite enclosures and positive weights.</exception>
    public static PreparedSplineIntersectionPatch PrepareHomogeneousSplineIntersectionPatch(HomogeneousBSplineSurface surface,
        Bounds2d? domain = null)
    {
        ArgumentNullException.ThrowIfNull(surface);
        var u = surface.DomainU;
        var v = surface.DomainV;
        var natural = new Bounds2d(u.Start, v.Start, u.End, v.End);
        var applied = ApplySplineIntersectionDomain(natural, Math.Max(surface.DegreeU, surface.DegreeV), domain ?? natural);
        var restriction = new HomogeneousSplineIntersectionRestriction(surface, applied);
        var nominal = restriction.Surface;
        return PrepareAppliedIntersectionPatch(nominal.Extract(applied), nominal, restriction.ReadCell, null, null, surface);
    }
}
