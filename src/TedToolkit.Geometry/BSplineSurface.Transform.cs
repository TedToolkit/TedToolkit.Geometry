// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmBSplineSurface::Transform, CreateMirrorSurface, and N_SrfTransform in USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Applies a spatial affine map to the surface on its original UV domain.</summary>
    /// <param name="transform">The spatial mapping, interpreted using <see cref="Transform3d"/>'s affine evaluation.</param>
    /// <returns>A surface with the same knots and weights, or this instance for the identity mapping.</returns>
    /// <exception cref="ArgumentException">The affine coefficients are nonfinite.</exception>
    /// <exception cref="ArithmeticException">A mapped control point exceeds the finite range.</exception>
    public BSplineSurface Transform(Transform3d transform)
    {
        if (transform == Transform3d.Identity)
            return this;
        if (!transform.Origin.IsFinite || !transform.XAxis.IsFinite || !transform.YAxis.IsFinite || !transform.ZAxis.IsFinite)
            throw new ArgumentException("The affine coefficients must be finite.", nameof(transform));

        var points = new Point3d[_controlPoints.Length];
        for (var i = 0; i < points.Length; i++)
        {
            points[i] = transform.Transform(_controlPoints[i]);
            if (!points[i].IsFinite)
                throw new ArithmeticException("A transformed surface control point exceeds the finite range.");
        }
        return CreateUnclamped(DegreeU, DegreeV, points, _knotsU, _knotsV, _weights);
    }

    /// <summary>Reflects the surface across a plane while retaining its UV parameterization.</summary>
    /// <param name="plane">A plane with a finite origin and unit normal.</param>
    /// <remarks>The reflected surface normal follows the cross product of its reflected U and V partials.</remarks>
    /// <exception cref="ArgumentException">The plane origin or normal is invalid.</exception>
    /// <exception cref="ArithmeticException">The reflection exceeds the finite range.</exception>
    public BSplineSurface Reflect(Plane3d plane)
    {
        if (!plane.IsValid || !Transform3d.Identity.TryReflect(plane.Origin, plane.Normal, out var reflection))
            throw new ArgumentException("The reflection plane requires a finite origin and a unit normal.", nameof(plane));
        if (!reflection.Origin.IsFinite)
            throw new ArithmeticException("The reflection translation exceeds the finite range.");

        return Transform(reflection);
    }
}
