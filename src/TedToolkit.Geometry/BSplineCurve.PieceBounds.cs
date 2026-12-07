// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts crv_piece_hull_points in SolidCore's nurbs/nurbs_crv.rs. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Encloses the clipped curve using the control hull of its refined spline.</summary>
    /// <param name="interval">A positive interval in the active domain.</param>
    /// <param name="bounds">Outward-rounded model bounds on success.</param>
    /// <returns>True when the curve is clamped and the clipped controls admit a finite enclosure.</returns>
    public bool TryGetCertifiedPieceBounds(ParameterInterval interval, out Bounds3d bounds)
    {
        bounds = default;
        if (!CertifiedSplinePieceBounds.CanClip(_knots, Degree, interval))
            return false;
        try
        {
            var controls = CertifiedSplinePieceBounds.ReadControls(_controlPoints, _weights, out var scale);
            return CertifiedSplinePieceBounds.TryEnclose(
                CertifiedSplinePieceBounds.Clip(controls, _knots, Degree, 1, interval), scale, out bounds);
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }
}
