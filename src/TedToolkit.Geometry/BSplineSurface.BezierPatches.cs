// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts decompose_to_bez in SolidCore's nurbs/srf_tool/p1.rs.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Decomposes the active chart into exact tensor-product Bézier patches.</summary>
    /// <returns>A rectangular array indexed by increasing U span and then increasing V span.</returns>
    /// <remarks>Each patch keeps its original UV interval. Boundary partials use the limit from inside the patch.</remarks>
    /// <exception cref="ArgumentException">The refined control grid exceeds array capacity.</exception>
    /// <exception cref="ArithmeticException">A clamped control or weight cannot be represented.</exception>
    public BSplineSurface[,] DecomposeToBezierPatches()
    {
        var clamped = Extract(ActiveSurfaceBounds);
        var refinedU = clamped.RefineBezierAxis(alongU: true, out var uBreaks);
        var refined = refinedU.RefineBezierAxis(alongU: false, out var vBreaks);
        if (uBreaks.Count == 2 && vBreaks.Count == 2)
            return new[,] { { refined } };

        var patches = new BSplineSurface[uBreaks.Count - 1, vBreaks.Count - 1];
        var width = DegreeU + 1;
        var height = DegreeV + 1;
        var controls = new Point3d[width * height];
        var weights = refined._weights.Length == 0 ? [] : new double[controls.Length];
        var knotsU = new double[2 * width];
        var knotsV = new double[2 * height];
        for (var u = 0; u < patches.GetLength(0); u++)
        {
            knotsU.AsSpan(0, width).Fill(uBreaks[u]);
            knotsU.AsSpan(width).Fill(uBreaks[u + 1]);
            for (var v = 0; v < patches.GetLength(1); v++)
            {
                knotsV.AsSpan(0, height).Fill(vBreaks[v]);
                knotsV.AsSpan(height).Fill(vBreaks[v + 1]);
                for (var i = 0; i < width; i++)
                {
                    var offset = (u * DegreeU + i) * refined._countV + v * DegreeV;
                    refined._controlPoints.AsSpan(offset, height).CopyTo(controls.AsSpan(i * height));
                    if (weights.Length != 0)
                        refined._weights.AsSpan(offset, height).CopyTo(weights.AsSpan(i * height));
                }
                patches[u, v] = new(DegreeU, DegreeV, controls, knotsU, knotsV, weights);
            }
        }
        return patches;
    }

    private BSplineSurface RefineBezierAxis(bool alongU, out List<double> breaks)
    {
        var knots = alongU ? _knotsU : _knotsV;
        var degree = alongU ? DegreeU : DegreeV;
        (breaks, _, var insertions) = SplineKnots.PlanBezierRefinement(knots, degree, MaxAxisInsertions(alongU));
        return insertions.Count == 0 ? this : InsertSortedKnots(alongU, CollectionsMarshal.AsSpan(insertions), nameof(insertions));
    }
}
