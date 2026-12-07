// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts N_SrfEvalPtNormalDeriv in USD BRep v1.0.2 and SolidCore's nurbs/srf_adv/p2.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Evaluates the oriented unit normal and its first and second derivatives.</summary>
    /// <param name="u">A finite parameter in the active U domain.</param>
    /// <param name="v">A finite parameter in the active V domain.</param>
    /// <param name="derivatives">The normal and its partials, or default when evaluation fails.</param>
    /// <param name="sideU">The side of an interior U knot. Endpoints use the in-domain side.</param>
    /// <param name="sideV">The side of an interior V knot. Endpoints use the in-domain side.</param>
    /// <returns>Whether the tangents define a regular normal and the derivatives fit finite doubles.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is outside its domain or a side is invalid.</exception>
    public bool TryEvaluateNormalDerivatives(double u, double v, out SurfaceNormalDerivatives3d derivatives,
        SplineKnotSide sideU = SplineKnotSide.Right, SplineKnotSide sideV = SplineKnotSide.Right)
    {
        ValidateDerivativeLocation(u, v, sideU, sideV);
        derivatives = default;
        Span<SurfaceTaylorControl> partials = stackalloc SurfaceTaylorControl[9];
        try
        {
            EvaluateDerivativeGridCore(u, v, new(3, 3, TotalOrder: true), sideU, sideV, [], partials);
        }
        catch (ArithmeticException)
        {
            return false;
        }
        if (!TryDifferentiateNormal(partials, out var jet))
            return false;
        var du = jet.U.ToVector();
        var dv = jet.V.ToVector();
        var duu = jet.UU.ToVector();
        var duv = jet.UV.ToVector();
        var dvv = jet.VV.ToVector();
        if (!(du.IsFinite && dv.IsFinite && duu.IsFinite && duv.IsFinite && dvv.IsFinite))
            return false;
        derivatives = new(jet.Normal.ToVector(), du, dv, duu, duv, dvv);
        return true;
    }

    private static bool TryDifferentiateNormal(ReadOnlySpan<SurfaceTaylorControl> partials, out ScaledNormalDerivatives jet)
    {
        var v = partials[0].Coordinates;
        var vv = partials[1].Coordinates;
        var vvv = partials[2].Coordinates;
        var u = partials[3].Coordinates;
        var uv = partials[4].Coordinates;
        var uvv = partials[5].Coordinates;
        var uu = partials[6].Coordinates;
        var uuv = partials[7].Coordinates;
        var uuu = partials[8].Coordinates;
        jet = default;
        if (!ScaledSurfaceNormal.TryCreate(u, v, uu, uv, vv, out var first))
            return false;
        var (normal, normalU, normalV, inverseLength, lengthU, lengthV) = first;
        var two = ScaledNumber.From(2);

        // The normalized cross-product partials share one inverse length.
        // Differentiating C = |C| N gives the remaining quotient terms.
        var crossUU = uuu.Cross(v).Add(uu.Cross(uv).Scale(two)).Add(u.Cross(uuv)).Scale(inverseLength);
        var crossUV = uuv.Cross(v).Add(uu.Cross(vv)).Add(u.Cross(uvv)).Scale(inverseLength);
        var crossVV = uvv.Cross(v).Add(uv.Cross(vv).Scale(two)).Add(u.Cross(vvv)).Scale(inverseLength);
        var lengthUU = normal.Dot(crossUU).Add(normalU.Dot(normalU));
        var lengthUV = normal.Dot(crossUV).Add(normalU.Dot(normalV));
        var lengthVV = normal.Dot(crossVV).Add(normalV.Dot(normalV));
        jet = new(normal, normalU, normalV,
            crossUU.Subtract(normalU.Scale(lengthU.Multiply(two))).Subtract(normal.Scale(lengthUU)),
            crossUV.Subtract(normalU.Scale(lengthV)).Subtract(normalV.Scale(lengthU)).Subtract(normal.Scale(lengthUV)),
            crossVV.Subtract(normalV.Scale(lengthV.Multiply(two))).Subtract(normal.Scale(lengthVV)));
        return true;
    }

    private readonly record struct ScaledNormalDerivatives(ScaledVector3d Normal, ScaledVector3d U, ScaledVector3d V,
        ScaledVector3d UU, ScaledVector3d UV, ScaledVector3d VV);
}
