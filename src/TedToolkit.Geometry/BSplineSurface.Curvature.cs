// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmSurface's second derivatives, geometric evaluation, and normal sections in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Evaluates the position and all first and second Cartesian partial derivatives.</summary>
    /// <param name="u">A finite parameter in the active U domain.</param>
    /// <param name="v">A finite parameter in the active V domain.</param>
    /// <param name="sideU">The side of an interior U knot. Endpoints use the in-domain side.</param>
    /// <param name="sideV">The side of an interior V knot. Endpoints use the in-domain side.</param>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is outside its domain or a side is invalid.</exception>
    /// <exception cref="ArithmeticException">The point or a derivative exceeds the finite coordinate range.</exception>
    public SurfaceDerivatives3d EvaluateJet(
        double u, double v, SplineKnotSide sideU = SplineKnotSide.Right, SplineKnotSide sideV = SplineKnotSide.Right)
    {
        Span<Vector3d> partials = stackalloc Vector3d[5];
        var point = EvaluateDerivatives(u, v, 2, partials, sideU, sideV);
        return new(point, partials[2], partials[0], partials[4], partials[3], partials[1]);
    }

    /// <summary>Evaluates the signed surface curvature and principal directions at the specified parameter.</summary>
    /// <param name="u">A finite parameter in the active U domain.</param>
    /// <param name="v">A finite parameter in the active V domain.</param>
    /// <param name="curvature">The curvature and fundamental forms, or the default value on failure.</param>
    /// <param name="sideU">The side of an interior U knot. Endpoints use the in-domain side.</param>
    /// <param name="sideV">The side of an interior V knot. Endpoints use the in-domain side.</param>
    /// <returns>Whether a tangent frame could be determined and all requested values are finite.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is outside its domain or a side is invalid.</exception>
    /// <exception cref="ArithmeticException">The surface point exceeds the finite coordinate range.</exception>
    public bool TryEvaluateCurvature(
        double u, double v, out SurfaceCurvature3d curvature,
        SplineKnotSide sideU = SplineKnotSide.Right, SplineKnotSide sideV = SplineKnotSide.Right)
    {
        curvature = default;
        return TryEvaluateCurvatureCore(u, v, sideU, sideV, out var result) && result.TryGetCurvature(out curvature);
    }

    /// <summary>Evaluates the signed normal curvature along the tangent projection of a spatial direction.</summary>
    /// <param name="u">A finite parameter in the active U domain.</param>
    /// <param name="v">A finite parameter in the active V domain.</param>
    /// <param name="direction">A finite direction with a nonzero tangent projection.</param>
    /// <param name="section">The unit tangent, surface normal, and signed curvature, or the default value on failure.</param>
    /// <param name="sideU">The side of an interior U knot. Endpoints use the in-domain side.</param>
    /// <param name="sideV">The side of an interior V knot. Endpoints use the in-domain side.</param>
    /// <returns>Whether a tangent direction and finite curvature could be determined.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is outside its domain or a side is invalid.</exception>
    /// <exception cref="ArithmeticException">The surface point exceeds the finite coordinate range.</exception>
    public bool TryEvaluateNormalSection(
        double u, double v, Vector3d direction, out SurfaceNormalSection3d section,
        SplineKnotSide sideU = SplineKnotSide.Right, SplineKnotSide sideV = SplineKnotSide.Right)
    {
        section = default;
        return TryEvaluateCurvatureCore(u, v, sideU, sideV, out var result) && result.TryGetNormalSection(direction, out section);
    }

    private bool TryEvaluateCurvatureCore(
        double u, double v, SplineKnotSide sideU, SplineKnotSide sideV, out SurfaceCurvatureEvaluation result,
        bool allowLimitingNormal = true)
    {
        ValidateDerivativeLocation(u, v, sideU, sideV);
        Span<SurfaceTaylorControl> partials = stackalloc SurfaceTaylorControl[5];
        EvaluateDerivativeGridCore(u, v, new(2, 2, true), sideU, sideV, [], partials);
        var du = partials[2].Coordinates;
        var dv = partials[0].Coordinates;
        Vector3d? limitingNormal = null;
        if (allowLimitingNormal && du.IsZero != dv.IsZero && TryEvaluateNormalCore(u, v, sideU, sideV, out var normal))
            limitingNormal = normal;

        return SurfaceCurvatureEvaluation.TryCreate(du, dv, partials[4].Coordinates, partials[3].Coordinates,
            partials[1].Coordinates, limitingNormal, out result);
    }
}
