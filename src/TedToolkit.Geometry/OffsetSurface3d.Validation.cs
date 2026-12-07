// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the interior intersection check in SolidCore's surface/surface/assert_valid/wrapped.rs.

namespace TedToolkit.Geometry;

/// <summary>The interior geometry of an offset over a modeled parameter rectangle.</summary>
public enum OffsetSurfaceInteriorGeometry
{
    /// <summary>The open rectangle is regular and represents each point once.</summary>
    Clear,
    /// <summary>At least one offset layer collapses to a lower-dimensional image.</summary>
    Collapsed,
    /// <summary>Distinct open-chart parameters cover the same part of the surface.</summary>
    Overlapping,
    /// <summary>The basis requires a general intersection search or the offset exceeds the available precision.</summary>
    Unmeasured,
}

public sealed partial class OffsetSurface3d
{
    /// <summary>Checks the interior of a plane or cylinder offset in the original parameter chart.</summary>
    /// <param name="domain">A finite, increasing rectangle in basis coordinates. Cylinder U is in radians.</param>
    /// <returns>The condition of the offset interior, including a collapsed intermediate layer.</returns>
    /// <remarks>Checks nested offsets in their application order. The matching endpoints of a single
    /// full turn lie on the chart boundary and do not constitute interior overlap.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The rectangle is invalid.</exception>
    public OffsetSurfaceInteriorGeometry CheckInteriorGeometry(Bounds2d domain)
    {
        if (!(domain.Width > 0 && double.IsFinite(domain.Width) && domain.Height > 0 && double.IsFinite(domain.Height)))
            throw new ArgumentOutOfRangeException(nameof(domain));

        Span<double> distances = stackalloc double[GeometryNesting.MaximumDepth];
        var count = 0;
        ISurface3d basis = this;
        while (basis is OffsetSurface3d offset)
        {
            if (offset.BasisExtension is not null)
                return OffsetSurfaceInteriorGeometry.Unmeasured;
            distances[count++] = offset.Distance;
            basis = offset.Basis;
        }

        if (basis is PlanarSurface3d)
            return OffsetSurfaceInteriorGeometry.Clear;
        if (basis is not CylinderSurface3d cylinder)
            return OffsetSurfaceInteriorGeometry.Unmeasured;

        var radius = cylinder.Radius;
        while (count > 0)
        {
            // A negative coefficient reverses the normal supplied by the basis chart.
            var distance = distances[--count];
            radius += radius > 0 ? distance : -distance;
            if (radius == 0)
                return OffsetSurfaceInteriorGeometry.Collapsed;
            if (!double.IsFinite(radius))
                return OffsetSurfaceInteriorGeometry.Unmeasured;
        }

        var allowance = CertifiedGeometry.Gamma(2) * Math.Max(Math.Tau, Math.Abs(domain.Min.X) + Math.Abs(domain.Max.X));
        return domain.Width - Math.Tau > allowance ? OffsetSurfaceInteriorGeometry.Overlapping : OffsetSurfaceInteriorGeometry.Clear;
    }
}
