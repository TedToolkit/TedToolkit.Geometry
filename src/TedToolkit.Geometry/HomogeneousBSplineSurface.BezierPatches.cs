// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the homogeneous control-net decomposition in SolidCore's nurbs/nurbs_srf.rs.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

public sealed partial class HomogeneousBSplineSurface
{
    /// <summary>Decomposes the surface into homogeneous Bézier patches in the original UV domain.</summary>
    /// <returns>A rectangular grid indexed by increasing U span and then increasing V span.</returns>
    /// <remarks>Full-multiplicity breaks retain both boundary nets.</remarks>
    /// <exception cref="ArgumentException">The refined grid exceeds array capacity.</exception>
    /// <exception cref="ArithmeticException">A clamped control is outside the finite range.</exception>
    public HomogeneousBSplineSurface[,] DecomposeToBezierPatches()
    {
        var domainU = DomainU;
        var domainV = DomainV;
        var refined = Extract(new(domainU.Start, domainV.Start, domainU.End, domainV.End));
        var (uBreaks, uOffsets, insertU) = SplineKnots.PlanBezierRefinement(refined._knotsU, DegreeU,
            (Array.MaxLength - refined._controls.Length) / refined._countV);
        refined = refined.InsertKnots(SurfaceParameterAxis.U, CollectionsMarshal.AsSpan(insertU));
        var (vBreaks, vOffsets, insertV) = SplineKnots.PlanBezierRefinement(refined._knotsV, DegreeV,
            (Array.MaxLength - refined._controls.Length) / (refined._controls.Length / refined._countV));
        refined = refined.InsertKnots(SurfaceParameterAxis.V, CollectionsMarshal.AsSpan(insertV));
        if (uBreaks.Count == 2 && vBreaks.Count == 2)
            return new[,] { { refined } };

        var patches = new HomogeneousBSplineSurface[uOffsets.Count, vOffsets.Count];
        var width = DegreeU + 1;
        var height = DegreeV + 1;
        var controls = new HomogeneousPoint3d[width * height];
        var uKnots = new double[2 * width];
        var vKnots = new double[2 * height];
        for (var u = 0; u < uOffsets.Count; u++)
        {
            uKnots.AsSpan(0, width).Fill(uBreaks[u]);
            uKnots.AsSpan(width).Fill(uBreaks[u + 1]);
            for (var v = 0; v < vOffsets.Count; v++)
            {
                vKnots.AsSpan(0, height).Fill(vBreaks[v]);
                vKnots.AsSpan(height).Fill(vBreaks[v + 1]);
                for (var i = 0; i < width; i++)
                {
                    var index = (uOffsets[u] + i) * refined._countV + vOffsets[v];
                    refined._controls.AsSpan(index, height).CopyTo(controls.AsSpan(i * height));
                }
                patches[u, v] = new(DegreeU, DegreeV, controls, uKnots, vKnots);
            }
        }
        return patches;
    }
}
