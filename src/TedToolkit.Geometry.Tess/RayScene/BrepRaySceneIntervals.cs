// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the outward ray slab arithmetic in cad-geom/src/interval.rs.

namespace TedToolkit.Geometry.Tess;

/// <summary>A closed enclosure of the raw ray parameter for a scene hit.</summary>
/// <param name="Lower">The inclusive lower bound.</param>
/// <param name="Upper">The inclusive upper bound.</param>
public readonly record struct BrepRaySceneInterval(double Lower, double Upper)
{
    private static BrepRaySceneInterval Whole => new(double.NegativeInfinity, double.PositiveInfinity);

    internal bool IsFiniteOrdered => double.IsFinite(Lower) && double.IsFinite(Upper) && Lower <= Upper;

    internal bool TryIntersect(BrepRaySceneInterval other, out BrepRaySceneInterval overlap)
    {
        overlap = new(Math.Max(Lower, other.Lower), Math.Min(Upper, other.Upper));
        return overlap.Lower <= overlap.Upper;
    }

    internal BrepRaySceneInterval SubtractPoint(double point)
    {
        if (Lower == point && Upper == point && double.IsFinite(point))
            return default;
        if (Lower == 0 && Upper == 0)
            return new(-point, -point);
        if (point == 0)
            return this;
        return Enclose(Lower - point, Upper - point);
    }

    internal BrepRaySceneInterval DivideByNonzeroPoint(double divisor)
    {
        if (!IsFiniteOrdered || !double.IsFinite(divisor) || divisor == 0)
            return Whole;
        if (divisor == 1)
            return this;
        if (divisor == -1)
            return new(-Upper, -Lower);
        if (Lower == 0 && Upper == 0)
            return default;
        var a = Lower / divisor;
        var b = Upper / divisor;
        return Enclose(Math.Min(a, b), Math.Max(a, b));
    }

    private static BrepRaySceneInterval Enclose(double lower, double upper) =>
        double.IsFinite(lower) && double.IsFinite(upper) && lower <= upper
            ? new(Math.BitDecrement(lower), Math.BitIncrement(upper))
            : Whole;
}

internal readonly record struct BrepRaySceneBounds(BrepRaySceneInterval X, BrepRaySceneInterval Y, BrepRaySceneInterval Z)
{
    internal bool IsFiniteOrdered => X.IsFiniteOrdered && Y.IsFiniteOrdered && Z.IsFiniteOrdered;

    internal bool TryIntersect(Point3d origin, Vector3d direction, BrepRaySceneInterval depth,
        out BrepRaySceneInterval band)
    {
        band = depth;
        return Clip(X, origin.X, direction.X, ref band) &&
            Clip(Y, origin.Y, direction.Y, ref band) &&
            Clip(Z, origin.Z, direction.Z, ref band);
    }

    private static bool Clip(BrepRaySceneInterval slab, double origin, double direction, ref BrepRaySceneInterval band)
    {
        if (direction == 0)
            return slab.Lower <= origin && origin <= slab.Upper;

        var parameter = slab.SubtractPoint(origin).DivideByNonzeroPoint(direction);
        return band.TryIntersect(parameter, out band);
    }
}
