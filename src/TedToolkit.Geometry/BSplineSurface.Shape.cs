// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmSurface's tangent projection and local shape queries in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Classifies the isoparametric bends relative to the oriented surface normal.</summary>
    /// <param name="u">A finite parameter in the active U domain.</param>
    /// <param name="v">A finite parameter in the active V domain.</param>
    /// <param name="shape">The local classification and bend directions, or the default value when unavailable.</param>
    /// <param name="sideU">The evaluation side at an interior U knot.</param>
    /// <param name="sideV">The evaluation side at an interior V knot.</param>
    /// <returns>Whether an oriented normal could be determined.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is outside its domain or a side is invalid.</exception>
    /// <exception cref="ArithmeticException">The surface point exceeds the finite coordinate range.</exception>
    public bool TryClassifyIsoParametricShape(
        double u, double v, out SurfaceIsoParametricShape shape,
        SplineKnotSide sideU = SplineKnotSide.Right, SplineKnotSide sideV = SplineKnotSide.Right)
    {
        ValidateDerivativeLocation(u, v, sideU, sideV);
        Span<SurfaceTaylorControl> partials = stackalloc SurfaceTaylorControl[5];
        EvaluateDerivativeGridCore(u, v, new(2, 2, true), sideU, sideV, [], partials);
        var normal = partials[2].Coordinates.Cross(partials[0].Coordinates);
        if (normal.IsZero)
        {
            shape = default;
            if (!TryEvaluateNormalCore(u, v, sideU, sideV, out var limit))
                return false;
            normal = ScaledVector3d.From(limit);
        }
        else
            normal = ScaledVector3d.From(normal.Unit(normal.Length));

        shape = SurfaceIsoParametricShape.ClassifyCore(normal, partials[4].Coordinates, partials[1].Coordinates);
        return true;
    }

    /// <summary>Projects spatial vectors into UV tangent coordinates at a surface parameter.</summary>
    /// <param name="u">A finite parameter in the active U domain.</param>
    /// <param name="v">A finite parameter in the active V domain.</param>
    /// <param name="vectors">The finite spatial vectors to project.</param>
    /// <param name="destination">A span large enough for one result per input.</param>
    /// <param name="sideU">The evaluation side at an interior U knot.</param>
    /// <param name="sideV">The evaluation side at an interior V knot.</param>
    /// <returns>Whether every projection has finite coordinates in the local tangent basis.</returns>
    /// <remarks>The local basis uses the actual partial derivatives. Failure preserves the destination.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is outside its domain or a side is invalid.</exception>
    /// <exception cref="ArgumentException">The destination is shorter than the input span.</exception>
    /// <exception cref="ArithmeticException">The surface point exceeds the finite coordinate range.</exception>
    public bool TryProjectTangents(
        double u, double v, ReadOnlySpan<Vector3d> vectors, Span<Vector2d> destination,
        SplineKnotSide sideU = SplineKnotSide.Right, SplineKnotSide sideV = SplineKnotSide.Right)
    {
        ValidateDerivativeLocation(u, v, sideU, sideV);
        SurfaceTangentBasis3d.ValidateDestination(vectors, destination);
        ReadScaledSurfaceTangents(u, v, sideU, sideV, out var du, out var dv);
        return SurfaceTangentBasis3d.ProjectCore(du.Coordinates, dv.Coordinates, vectors, destination);
    }
}
