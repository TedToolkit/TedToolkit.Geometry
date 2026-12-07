// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the grid reconstruction in SolidCore's topology/brep/sheet.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A face and its rectangle in a shared spline parameter chart.</summary>
public readonly record struct BrepSplineGridCell(BrepFaceId Face, Bounds2d Domain);

/// <summary>The spline reconstructed from a rectangular grid of whole spline faces.</summary>
/// <param name="Surface">The joined surface in the original chart.</param>
/// <param name="Cells">The cells ordered by increasing U interval, then by increasing V interval.</param>
/// <param name="UCuts">The interior U cuts in increasing order.</param>
/// <param name="VCuts">The interior V cuts in increasing order.</param>
public sealed record BrepSplineSheetGrid(BSplineSurface Surface, ImmutableArray<BrepSplineGridCell> Cells,
    ImmutableArray<double> UCuts, ImmutableArray<double> VCuts);

public sealed partial class Brep
{
    /// <summary>Joins the whole spline faces of this snapshot when their nets form one rectangular grid.</summary>
    /// <param name="grid">The joined surface and face map on success.</param>
    /// <returns>True when the cells tile a rectangle and have exact continuation of their shared rows.</returns>
    /// <remarks>Adjacent cells require the same degrees, weight representation and transverse knots.
    /// Shared controls and weights must agree bit for bit. A joint knot can be retained when it cannot be removed exactly.</remarks>
    public bool TryReadSplineSheetGrid([NotNullWhen(true)] out BrepSplineSheetGrid? grid) =>
        TryReadSplineSheetGridCore(requireSingleTrimPerSide: true, out grid);

    private bool TryReadSplineSheetGridCore(bool requireSingleTrimPerSide, [NotNullWhen(true)] out BrepSplineSheetGrid? grid,
        CancellationToken cancellationToken = default)
    {
        grid = null;
        if (_faces.Length == 0)
            return false;
        var uSet = new SortedSet<double>();
        var vSet = new SortedSet<double>();
        foreach (var face in _faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var bounds = face.NurbsForm.ActiveSurfaceBounds;
            if (face.Loops.Length != 1 || face.Plane is not null || face.SurfaceLabel is not null ||
                face.ProceduralBlend is not null || face.ProceduralSweep is not null || bounds != face.Surface.ActiveSurfaceBounds)
                return false;
            if (requireSingleTrimPerSide)
                try
                {
                    _ = ReadSplineFaceSides(face);
                }
                catch (NotSupportedException)
                {
                    return false;
                }
            uSet.Add(bounds.Min.X);
            uSet.Add(bounds.Max.X);
            vSet.Add(bounds.Min.Y);
            vSet.Add(bounds.Max.Y);
        }
        var u = uSet.ToArray();
        var v = vSet.ToArray();
        var columns = u.Length - 1;
        var rows = v.Length - 1;
        if ((long)columns * rows != _faces.Length)
            return false;

        var cells = new BrepSplineGridCell[_faces.Length];
        var surfaces = new BSplineSurface?[_faces.Length];
        for (var face = 0; face < _faces.Length; face++)
        {
            var spline = _faces[face].NurbsForm;
            var bounds = spline.ActiveSurfaceBounds;
            var i = Array.BinarySearch(u, bounds.Min.X);
            var j = Array.BinarySearch(v, bounds.Min.Y);
            if (i < 0 || i >= columns || j < 0 || j >= rows || u[i + 1] != bounds.Max.X || v[j + 1] != bounds.Max.Y)
                return false;
            var index = i * rows + j;
            if (surfaces[index] is not null)
                return false;
            surfaces[index] = spline;
            cells[index] = new(new(face), bounds);
        }

        BSplineSurface? joined = null;
        for (var i = 0; i < columns; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var line = surfaces[i * rows]!;
            for (var j = 1; j < rows; j++)
            {
                var next = JoinSplineGridPieces(line, surfaces[i * rows + j]!, alongU: false);
                if (next is null)
                    return false;
                line = next;
            }
            joined = joined is null ? line : JoinSplineGridPieces(joined, line, alongU: true);
            if (joined is null)
                return false;
        }
        grid = new(joined!, [.. cells], [.. u.AsSpan(1, columns - 1)], [.. v.AsSpan(1, rows - 1)]);
        return true;
    }

    private static BSplineSurface? JoinSplineGridPieces(BSplineSurface first, BSplineSurface second, bool alongU)
    {
        if (!alongU)
            return JoinSplineGridPieces(first.SwapUV(), second.SwapUV(), alongU: true)?.SwapUV();
        var width = first.ControlPointCountV;
        if (first.DegreeU != second.DegreeU || first.DegreeV != second.DegreeV ||
            first.Weights.IsEmpty != second.Weights.IsEmpty || first.DomainU.End != second.DomainU.Start ||
            !SameBits(first.KnotsU[^1], second.KnotsU[0]) || first.KnotsV.Length != second.KnotsV.Length)
            return null;
        for (var i = 0; i < first.KnotsV.Length; i++)
            if (!SameBits(first.KnotsV[i], second.KnotsV[i]))
                return null;
        var tail = first.ControlPoints[^width..];
        var head = second.ControlPoints[..width];
        var rational = !first.Weights.IsEmpty;
        for (var i = 0; i < width; i++)
        {
            var a = tail[i];
            var b = head[i];
            if (!SameBits(a.X, b.X) || !SameBits(a.Y, b.Y) || !SameBits(a.Z, b.Z) ||
                rational && !SameBits(first.Weights[^(width - i)], second.Weights[i]))
                return null;
        }

        Point3d[] controls = [.. first.ControlPoints, .. second.ControlPoints[width..]];
        double[] weights = rational ? [.. first.Weights, .. second.Weights[width..]] : [];
        var degree = first.DegreeU;
        double[] knots = [.. first.KnotsU[..^1], .. second.KnotsU[(degree + 1)..]];
        var joined = BSplineSurface.CreateUnclamped(degree, first.DegreeV, controls, knots, first.KnotsV, weights);
        return joined.RemoveKnotU(first.DomainU.End, 0, degree).Surface;

        static bool SameBits(double a, double b) => BitConverter.DoubleToInt64Bits(a) == BitConverter.DoubleToInt64Bits(b);
    }
}
