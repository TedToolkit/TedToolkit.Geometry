// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts continuation_certified in mass/integrator/properties.rs.

namespace TedToolkit.Geometry;

internal static partial class CertifiedSplinePartials
{
    private const int MaximumWeightCuts = 16;

    internal static bool TryCertifyContinuedWeights(BSplineSurface surface, Bounds2d domain)
    {
        if (!domain.IsBounded || !(domain.Width > 0 && double.IsFinite(domain.Width)) ||
            !(domain.Height > 0 && double.IsFinite(domain.Height)))
            return false;
        if (surface.Weights.IsEmpty)
            return true;

        var net = new Net(surface);
        var natural = surface.ActiveSurfaceBounds;
        var columns = ReadKnotWindows(net.KnotsU, net.DegreeU, net.CountU, domain.U);
        var rows = ReadKnotWindows(net.KnotsV, net.DegreeV, net.CountV, domain.V);
        var pending = new Stack<(KnotWindow U, KnotWindow V, int Cuts)>();
        foreach (var u in columns)
            foreach (var v in rows)
                if (u.Min < u.Max && v.Min < v.Max &&
                    (!natural.U.Contains(u.Min) || !natural.U.Contains(u.Max) ||
                     !natural.V.Contains(v.Min) || !natural.V.Contains(v.Max)))
                    pending.Push((u, v, 0));

        while (pending.TryPop(out var cell))
        {
            if (HasPositiveBernsteinWeights(net, surface.Weights, cell.U, cell.V))
                continue;
            var uMid = double.Lerp(cell.U.Min, cell.U.Max, .5);
            var vMid = double.Lerp(cell.V.Min, cell.V.Max, .5);
            if (cell.Cuts >= MaximumWeightCuts || !HasPositiveBernsteinWeights(net, surface.Weights,
                    new(cell.U.Span, uMid, uMid), new(cell.V.Span, vMid, vMid)))
                return false;

            var splitU = cell.U.Min < uMid && uMid < cell.U.Max;
            var splitV = cell.V.Min < vMid && vMid < cell.V.Max;
            if (splitU && (!splitV || (cell.U.Max - cell.U.Min) / natural.Width >= (cell.V.Max - cell.V.Min) / natural.Height))
            {
                pending.Push((cell.U with { Min = uMid }, cell.V, cell.Cuts + 1));
                pending.Push((cell.U with { Max = uMid }, cell.V, cell.Cuts + 1));
            }
            else if (splitV)
            {
                pending.Push((cell.U, cell.V with { Min = vMid }, cell.Cuts + 1));
                pending.Push((cell.U, cell.V with { Max = vMid }, cell.Cuts + 1));
            }
            else
                return false;
        }
        return true;
    }

    private static bool HasPositiveBernsteinWeights(Net net, ReadOnlySpan<double> weights, KnotWindow u, KnotWindow v)
    {
        var width = net.DegreeU + 1;
        var height = net.DegreeV + 1;
        var firstU = u.Span - net.DegreeU;
        var firstV = v.Span - net.DegreeV;
        var length = checked(width * height);
        Span<Control> grid = length <= 64 ? stackalloc Control[length] : new Control[length];
        var workSize = Math.Max(width, height);
        Span<Control> work = workSize <= 32 ? stackalloc Control[workSize] : new Control[workSize];
        for (var j = 0; j < height; j++)
        {
            for (var i = 0; i < width; i++)
            {
                for (var k = 0; k < width; k++)
                    work[k] = new(default, ScaledNumber.From(weights[(firstU + k) * net.CountV + firstV + j]), default, default);
                if (!TryBlossomPiece(net.KnotsU, firstU, work[..width], u.Min, u.Max, i, out grid[i * height + j]))
                    return false;
            }
        }
        for (var i = 0; i < width; i++)
        {
            var row = grid.Slice(i * height, height);
            for (var j = 0; j < height; j++)
            {
                row.CopyTo(work);
                if (!TryBlossomPiece(net.KnotsV, firstV, work[..height], v.Min, v.Max, j, out var control) ||
                    control.Weight.Subtract(control.WeightError).Significand <= 0)
                    return false;
            }
        }
        return true;
    }
}
