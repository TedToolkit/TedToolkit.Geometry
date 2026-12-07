// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmCrvOnSurf::Transform and CreateMirrorCurve in USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class CurveOnSurface
{
    /// <summary>Applies a spatial affine map to the supporting surface.</summary>
    /// <param name="transform">The spatial mapping, interpreted using <see cref="Transform3d"/>'s affine evaluation.</param>
    /// <returns>A trace with the original UV spline and clipping rectangle, or this instance for the identity mapping.</returns>
    /// <exception cref="ArgumentException">The affine coefficients are nonfinite.</exception>
    /// <exception cref="ArithmeticException">A mapped surface control point exceeds the finite range.</exception>
    public CurveOnSurface Transform(Transform3d transform)
    {
        var mapped = Surface.Transform(transform);
        return ReferenceEquals(Surface, mapped) ? this : new(mapped, ParameterCurve, SurfaceDomain, _continueEndSpans, _useStoredUv);
    }

    /// <summary>Reflects the supporting surface across a plane.</summary>
    /// <param name="plane">A plane with a finite origin and unit normal.</param>
    /// <returns>A trace with the original UV spline and clipping rectangle on the reflected surface.</returns>
    /// <exception cref="ArgumentException">The plane origin or normal is invalid.</exception>
    /// <exception cref="ArithmeticException">The reflection exceeds the finite range.</exception>
    public CurveOnSurface Reflect(Plane3d plane) => new(Surface.Reflect(plane), ParameterCurve, SurfaceDomain, _continueEndSpans, _useStoredUv);
}
