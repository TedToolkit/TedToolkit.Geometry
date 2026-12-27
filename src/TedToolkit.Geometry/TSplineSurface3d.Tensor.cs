// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-nurbs/src/tspline/extract.rs::from_tensor and to_tensor.

namespace TedToolkit.Geometry;

public sealed partial class TSplineSurface3d
{
    /// <summary>Creates a regular T-spline over the active rectangle of an odd-degree tensor surface.</summary>
    /// <param name="surface">A polynomial or positive-weight spline. Both degrees must be odd and at most 15.</param>
    /// <returns>The same surface on a complete T-mesh in its original parameter units.</returns>
    /// <remarks>Boundary rays repeat the first and last grid lines. If either axis has
    /// insufficient end copies to reproduce its knots this way, both axes are clamped
    /// to the active rectangle before the frame is read.</remarks>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="NotSupportedException">The degree or control grid exceeds the T-spline limits.</exception>
    /// <exception cref="ArithmeticException">A weighted control or its projection is unrepresentable.</exception>
    public static TSplineSurface3d FromTensor(BSplineSurface surface)
    {
        ArgumentNullException.ThrowIfNull(surface);
        var pu = surface.DegreeU;
        var pv = surface.DegreeV;
        if ((pu & 1) == 0 || (pv & 1) == 0 || pu > 15 || pv > 15)
            throw new NotSupportedException("A T-spline needs odd degrees from one through fifteen.");

        if (surface.ControlPoints.Length > MaxGridPoints || surface.KnotsU.Length > 1 << 14 || surface.KnotsV.Length > 1 << 14)
            throw new NotSupportedException("The source tensor exceeds the knot or control net limit.");

        var hu = (pu + 1) / 2;
        var hv = (pv + 1) / 2;
        if (!HasTensorPadding(surface.KnotsU, hu) || !HasTensorPadding(surface.KnotsV, hv))
            surface = surface.Extract(surface.ActiveSurfaceBounds);

        // Tensor control i,j is at j * nu + i in the native T-mesh, but
        // at i * nv + j in the surface editor.
        var nu = surface.ControlPointCountU;
        var nv = surface.ControlPointCountV;
        CheckGridSize(nu, nv);
        var net = new HomogeneousPoint3d[nu * nv];
        var weights = surface.Weights;
        for (var j = 0; j < nv; j++)
            for (var i = 0; i < nu; i++)
            {
                var at = i * nv + j;
                net[j * nu + i] = HomogeneousPoint3d.FromCartesian(surface.ControlPoints[at],
                    weights.IsEmpty ? 1 : weights[at]);
            }
        return CreateHomogeneousGrid(pu, pv, surface.KnotsU[hu..^hu], surface.KnotsV[hv..^hv], net);

        static bool HasTensorPadding(ReadOnlySpan<double> knots, int count)
        {
            for (var i = 1; i <= count; i++)
                if (knots[i] != knots[0] || knots[^(i + 1)] != knots[^1])
                    return false;
            return true;
        }
    }

    /// <summary>Reads a regular grid as a tensor spline with the frame knots restored.</summary>
    /// <returns>The polynomial or rational surface in its own chart. V varies fastest in the returned control net.</returns>
    /// <remarks>Authored frame knots outside the chart are retained. Use
    /// <see cref="BSplineSurface.Extract"/> on the active rectangle for clamped boundaries.
    /// To extend partial grid lines first, call <see cref="AsOneTensor"/>.</remarks>
    /// <exception cref="NotSupportedException">The grid has T-junctions or missing runs.</exception>
    public BSplineSurface ToTensor()
    {
        if (!IsRegular)
            throw new NotSupportedException("A grid with incomplete lines requires refinement before tensor conversion.");
        var nu = KnotsU.Length;
        var nv = KnotsV.Length;
        var points = new Point3d[nu * nv];
        var weights = Weights.IndexOfAnyExcept(1d) >= 0 ? new double[points.Length] : [];
        for (var j = 0; j < nv; j++)
            for (var i = 0; i < nu; i++)
            {
                var at = i * nv + j;
                points[at] = ProjectedControl(j * nu + i);
                if (weights.Length != 0)
                    weights[at] = Weights[j * nu + i];
            }
        return BSplineSurface.FromControlNet(DegreeU, DegreeV, points, Expanded(KnotsU, DegreeU), Expanded(KnotsV, DegreeV), weights);

        static double[] Expanded(ReadOnlySpan<double> grid, int degree)
        {
            var pad = (degree + 1) / 2;
            var knots = new double[grid.Length + degree + 1];
            knots.AsSpan(0, pad).Fill(grid[0]);
            grid.CopyTo(knots.AsSpan(pad));
            knots.AsSpan(knots.Length - pad).Fill(grid[^1]);
            return knots;
        }
    }
}
