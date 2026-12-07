// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the exact convex cell and separating halfspace proof in extinct_branches/cell.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal bool IsPlanarBranchConsumed(PlanarCellSupport[] source, double wall, double separationTolerance,
        CancellationToken cancellationToken, out bool unseparated)
    {
        const double oppositeAngle = .0001 * (Math.PI / 180);
        var oppositeBand = 2 * Math.Sin(oppositeAngle / 2);
        ExactBranchVertex[]? exactVertices = null;
        var readVertices = false;
        unseparated = false;
        // The last support is the temporary cap at the attachment. Only exposed planes move.
        for (var i = 0; i < source.Length - 2; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var a = source[i] with { Level = source[i].Level - wall };
            for (var j = i + 1; j < source.Length - 1; j++)
            {
                var b = source[j] with { Level = source[j].Level - wall };
                if (a.Normal.Add(b.Normal).Length > oppositeBand)
                    continue;
                if (a.Normal == b.Normal.Scale(-1))
                {
                    // With exactly opposite normals the sum of the excesses is constant in space.
                    var width = FloatingPointExpansion.Add([a.Level], [b.Level]);
                    if (AllFinite(width) && FloatingPointExpansion.Sign(width) <= 0)
                        return true;
                    unseparated |= a.Level + b.Level <= separationTolerance;
                    continue;
                }

                if (!readVertices)
                {
                    exactVertices = ReadExactBranchVertices(source, cancellationToken);
                    readVertices = true;
                }
                if (exactVertices is not null && ExcludesInterior(exactVertices, a, b, cancellationToken))
                    return true;
            }
        }
        return false;
    }

    private ExactBranchVertex[]? ReadExactBranchVertices(PlanarCellSupport[] planes, CancellationToken cancellationToken)
    {
        var incidence = new List<int>?[_vertices.Length];
        for (var face = 0; face < _faces.Length; face++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var loop = GetLoop(_faces[face].Loops[0]);
            foreach (var use in loop.Edges)
            {
                var edge = GetEdge(use.Edge);
                var start = use.IsReversed ? edge.EndVertex : edge.StartVertex;
                if (start is not { } vertex)
                    return null;
                (incidence[vertex.Index] ??= []).Add(face);
            }
        }

        var triples = new HashSet<(int, int, int)>();
        var points = new ExactBranchVertex[incidence.Length];
        for (var i = 0; i < points.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (incidence[i] is not [var a, var b, var c] || !triples.Add((a, b, c)) ||
                !TryIntersectBranchPlanes(planes[a], planes[b], planes[c], out var point))
                return null;
            for (var face = 0; face < planes.Length; face++)
            {
                if (face == a || face == b || face == c)
                    continue;
                if (!TryBranchPlaneExcess(point, planes[face], out var excess) || FloatingPointExpansion.Sign(excess) >= 0)
                    return null;
            }
            points[i] = point;
        }
        return points.Length >= 4 ? points : null;
    }

    private static bool ExcludesInterior(ExactBranchVertex[] points, PlanarCellSupport a, PlanarCellSupport b,
        CancellationToken cancellationToken)
    {
        // The sum is affine. Nonnegative values at every vertex certify an empty interior in the cell.
        foreach (var point in points)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!TryBranchPlaneExcess(point, a, out var first) || !TryBranchPlaneExcess(point, b, out var second))
                return false;
            var sum = FloatingPointExpansion.Add(first, second);
            if (!AllFinite(sum) || FloatingPointExpansion.Sign(sum) < 0)
                return false;
        }
        return true;
    }

    private static bool TryIntersectBranchPlanes(PlanarCellSupport a, PlanarCellSupport b, PlanarCellSupport c,
        [NotNullWhen(true)] out ExactBranchVertex? point)
    {
        point = null;
        if (!FloatingPointExpansion.TryDeterminant(a.Normal, b.Normal, c.Normal, out var denominator) || !AllFinite(denominator))
            return false;
        var sign = FloatingPointExpansion.Sign(denominator);
        if (sign == 0 || !FloatingPointExpansion.TryCross(b.Normal, c.Normal, out var bc) ||
            !FloatingPointExpansion.TryCross(c.Normal, a.Normal, out var ca) ||
            !FloatingPointExpansion.TryCross(a.Normal, b.Normal, out var ab) ||
            !TrySumScaled(bc.X, ca.X, ab.X, a.Level * sign, b.Level * sign, c.Level * sign, out var x) ||
            !TrySumScaled(bc.Y, ca.Y, ab.Y, a.Level * sign, b.Level * sign, c.Level * sign, out var y) ||
            !TrySumScaled(bc.Z, ca.Z, ab.Z, a.Level * sign, b.Level * sign, c.Level * sign, out var z))
            return false;
        if (sign < 0)
            for (var i = 0; i < denominator.Length; i++)
                denominator[i] = -denominator[i];
        point = new(x, y, z, denominator);
        return true;
    }

    private static bool TryBranchPlaneExcess(ExactBranchVertex point, PlanarCellSupport plane, [NotNullWhen(true)] out double[]? excess)
    {
        excess = null;
        if (!TrySumScaled(point.X, point.Y, point.Z, plane.Normal.X, plane.Normal.Y, plane.Normal.Z, out var at) ||
            !FloatingPointExpansion.TryScale(point.Denominator, plane.Level, out var level))
            return false;
        var difference = FloatingPointExpansion.Subtract(at, level);
        if (!AllFinite(difference))
            return false;
        excess = difference;
        return true;
    }

    private static bool TrySumScaled(double[] first, double[] second, double[] third, double a, double b, double c,
        [NotNullWhen(true)] out double[]? result)
    {
        result = null;
        if (!FloatingPointExpansion.TryScale(first, a, out var x) || !FloatingPointExpansion.TryScale(second, b, out var y) ||
            !FloatingPointExpansion.TryScale(third, c, out var z))
            return false;
        var sum = FloatingPointExpansion.Add(FloatingPointExpansion.Add(x, y), z);
        if (!AllFinite(sum))
            return false;
        result = sum;
        return true;
    }

    private static bool AllFinite(ReadOnlySpan<double> expansion)
    {
        foreach (var value in expansion)
            if (!double.IsFinite(value))
                return false;
        return true;
    }

    private sealed record ExactBranchVertex(double[] X, double[] Y, double[] Z, double[] Denominator);
}
