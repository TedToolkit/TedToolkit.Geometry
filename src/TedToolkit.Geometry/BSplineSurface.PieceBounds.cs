// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts srf_piece_box in SolidCore's nurbs/nurbs_srf.rs. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Encloses the clipped surface with the convex hull bounds of its refined control net.</summary>
    /// <param name="domain">A positive UV rectangle within the active domain.</param>
    /// <param name="bounds">Outward-rounded model bounds on success.</param>
    /// <returns>True when the original surface is clamped and the clipped controls admit a finite enclosure.</returns>
    public bool TryGetCertifiedPieceBounds(Bounds2d domain, out Bounds3d bounds)
    {
        bounds = default;
        if (!CertifiedSplinePieceBounds.CanClip(_knotsU, DegreeU, domain.U) ||
            !CertifiedSplinePieceBounds.CanClip(_knotsV, DegreeV, domain.V))
            return false;
        try
        {
            var controls = CertifiedSplinePieceBounds.ReadControls(_controlPoints, _weights, out var scale);
            return CertifiedSplinePieceBounds.TryEnclose(
                CertifiedSplinePieceBounds.ClipSurface(controls, _knotsU, _knotsV, DegreeU, DegreeV, domain), scale, out bounds);
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }
}
