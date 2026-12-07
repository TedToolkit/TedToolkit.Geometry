// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the positive-weight requirement of srf_piece_box in SolidCore's nurbs/nurbs_srf.rs.

namespace TedToolkit.Geometry;

public sealed partial class HomogeneousBSplineSurface
{
    /// <summary>Encloses the clipped positive-weight surface in model space.</summary>
    /// <param name="domain">A positive UV rectangle within the active domain.</param>
    /// <param name="bounds">Outward-rounded model bounds on success.</param>
    /// <returns>True for clamped, positive-weight controls that admit a finite enclosure. A cut that ends at an interior
    /// full knot break has no enclosure from the inside limit alone.</returns>
    public bool TryGetCertifiedPieceBounds(Bounds2d domain, out Bounds3d bounds)
    {
        bounds = default;
        if (!CertifiedSplinePieceBounds.CanClip(_knotsU, DegreeU, domain.U) ||
            !CertifiedSplinePieceBounds.CanClip(_knotsV, DegreeV, domain.V) ||
            !CertifiedSplinePieceBounds.TryReadControls(_controls, out var controls))
            return false;
        try
        {
            return CertifiedSplinePieceBounds.TryEnclose(
                CertifiedSplinePieceBounds.ClipSurface(controls, _knotsU, _knotsV, DegreeU, DegreeV, domain), 1, out bounds);
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }
}
