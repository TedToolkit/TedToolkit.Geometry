// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-nurbs/src/tspline/mod.rs::{sides,blend_at,blending,normal}
// and cad-geom/src/vec_geom.rs::Vec3Geom::normalized.

namespace TedToolkit.Geometry;

public sealed partial class TSplineSurface3d
{
    /// <summary>Evaluates one control's unweighted blending function in the authored chart.</summary>
    /// <param name="vertex">The zero-based control index, including the hidden frame.</param>
    /// <param name="u">A parameter in the active U interval.</param>
    /// <param name="v">A parameter in the active V interval.</param>
    /// <returns>The product of the two local basis values, zero outside their joint support.</returns>
    /// <remarks>The local supports include T-junctions. No control weight or rational denominator
    /// is applied. Each direction uses the right limit except at its active maximum.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A parameter or control index is outside the surface.</exception>
    public double EvaluateBlendingFunction(int vertex, double u, double v)
    {
        if (!ActiveSurfaceBounds.U.Contains(u))
            throw new ArgumentOutOfRangeException(nameof(u));
        if (!ActiveSurfaceBounds.V.Contains(v))
            throw new ArgumentOutOfRangeException(nameof(v));
        CheckVertex(vertex);

        var s = LocalU(vertex);
        var t = LocalV(vertex);
        if (u < _mesh.U[s[0]] || u > _mesh.U[s[^1]] || v < _mesh.V[t[0]] || v > _mesh.V[t[^1]])
            return 0;

        var end = ActiveSurfaceBounds.Max;
        Span<double> ku = stackalloc double[DegreeU + 2];
        Span<double> kv = stackalloc double[DegreeV + 2];
        CopyKnots(s, _mesh.U, ku);
        CopyKnots(t, _mesh.V, kv);
        Span<double> a = stackalloc double[1];
        Span<double> b = stackalloc double[1];
        SplineKnots.EvaluateLocalBasisDerivatives(ku, u, a, u == end.X ? SplineKnotSide.Left : SplineKnotSide.Right);
        SplineKnots.EvaluateLocalBasisDerivatives(kv, v, b, v == end.Y ? SplineKnotSide.Left : SplineKnotSide.Right);
        return a[0] * b[0];
    }

    /// <summary>Evaluates the oriented unit normal when the two first partials span a regular tangent plane.</summary>
    /// <param name="u">A parameter in the active U interval.</param>
    /// <param name="v">A parameter in the active V interval.</param>
    /// <param name="normal">The normalized U partial crossed with the V partial, or zero on failure.</param>
    /// <returns>True when the cross product has finite root-sum-square length strictly above 1e-9.</returns>
    /// <remarks>Each direction takes the right limit at an interior knot and the left limit at its upper endpoint.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is outside the surface.</exception>
    /// <exception cref="ArithmeticException">The homogeneous point has no finite projection.</exception>
    public bool TryEvaluateNormal(double u, double v, out Vector3d normal)
    {
        normal = default;
        Vector3d cross;
        try
        {
            var (_, du, dv) = EvaluateWithDerivatives(u, v);
            cross = du.Cross(dv);
        }
        catch (ArithmeticException)
        {
            // Overflowing partials yield no normal. A failed projection is a
            // surface evaluation error and must still reach the caller.
            _ = Evaluate(u, v);
            return false;
        }
        // The pin squares before rooting: an overflowing sum rejects the
        // normal even if rescaling the cross product could recover a direction.
        var length = Math.Sqrt(cross.LengthSquared);
        if (!(length > 1e-9 && double.IsFinite(length)))
            return false;
        normal = cross.Divide(length);
        return true;
    }
}
