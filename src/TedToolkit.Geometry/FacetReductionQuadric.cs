// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's area-weighted endpoint quadrics in mesh_reduce/quadric.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal readonly record struct FacetReductionQuadric(double XX, double XY, double XZ, double XW, double YY, double YZ,
    double YW, double ZZ, double ZW, double WW)
{
    internal static bool TryCreate(Vector3d a, Vector3d b, Vector3d c, out FacetReductionQuadric quadric)
    {
        quadric = default;
        if (!a.IsFinite || !b.IsFinite || !c.IsFinite)
            return false;
        var normal = b.Subtract(a).Cross(c.Subtract(a));
        var length = normal.Length;
        var area = length * .5;
        if (!double.IsNormal(area))
            return false;
        var unit = normal.Divide(length);
        var (x, y, z) = (unit.X, unit.Y, unit.Z);
        var d = -unit.Dot(a);
        var candidate = new FacetReductionQuadric(area * x * x, area * x * y, area * x * z, area * x * d,
            area * y * y, area * y * z, area * y * d, area * z * z, area * z * d, area * d * d);
        if (!candidate.IsFinite)
            return false;
        quadric = candidate;
        return true;
    }

    internal bool TryMerge(FacetReductionQuadric other, out FacetReductionQuadric sum)
    {
        sum = new(XX + other.XX, XY + other.XY, XZ + other.XZ, XW + other.XW, YY + other.YY,
            YZ + other.YZ, YW + other.YW, ZZ + other.ZZ, ZW + other.ZW, WW + other.WW);
        return sum.IsFinite;
    }

    internal bool TryEvaluatePair(FacetReductionQuadric other, Vector3d point, out double cost)
    {
        cost = 0;
        if (!point.IsFinite || !TryMerge(other, out var q))
            return false;
        var (x, y, z) = (point.X, point.Y, point.Z);
        var value = q.XX * x * x + 2 * q.XY * x * y + 2 * q.XZ * x * z + 2 * q.XW * x +
            q.YY * y * y + 2 * q.YZ * y * z + 2 * q.YW * y + q.ZZ * z * z + 2 * q.ZW * z + q.WW;
        if (!double.IsFinite(value))
            return false;
        cost = Math.Max(0, value);
        return true;
    }

    private bool IsFinite => double.IsFinite(XX) && double.IsFinite(XY) && double.IsFinite(XZ) && double.IsFinite(XW) &&
        double.IsFinite(YY) && double.IsFinite(YZ) && double.IsFinite(YW) && double.IsFinite(ZZ) && double.IsFinite(ZW) && double.IsFinite(WW);
}
