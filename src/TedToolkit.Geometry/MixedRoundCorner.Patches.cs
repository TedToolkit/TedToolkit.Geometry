// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the G1 corner patch construction in SolidCore's blend_corner/mixed.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

internal static partial class MixedRoundCorner
{
    // Constructs the two corner sheets from the untrimmed blend charts and the supporting wall frame.
    internal static bool TryCreateMixedPatches(BSplineSurface convex, BSplineSurface concave, MixedCornerSupportFrame support,
        Point3d crossingSeed, double tolerance, [NotNullWhen(true)] out MixedCornerSurface3d[]? patches,
        out MixedRoundCornerPlacement placement, bool chamfer = false)
    {
        patches = null;
        placement = default;
        if (!support.CommonNormal.TryNormalizeDirection(out var normal))
            return false;
        var plane = new Plane3d(support.Vertex, normal);
        if (!TryLocateRails(convex, concave, plane, support.Vertex, support.Seam, crossingSeed, tolerance / 32, out var located) ||
            !TryCreateTrim(convex, concave, plane, support.Vertex, located.Convex, located.Concave, tolerance, out var lowerTrim) ||
            !TryCreateTrim(concave, convex, plane, support.Vertex, located.Concave, located.Convex, tolerance, out var upperTrim))
            return false;

        try
        {
            var (lower, lowerParameters, lowerTangent) = lowerTrim.AlignBoundary();
            var (upper, upperParameters, upperTangent) = upperTrim.AlignBoundary();
            var convexTrim = new MixedCornerPreparedTrim(lower.NormalizeEndpointWeights(), lowerTangent, CreateWallRail(convex, located.Convex));
            var concaveTrim = new MixedCornerPreparedTrim(upper.NormalizeEndpointWeights(), upperTangent, CreateWallRail(concave, located.Concave));
            var hasSides = chamfer
                ? TryCreateChamferSides(convexTrim, concaveTrim, support, out var ribbons)
                : TryCreateRoundRibbons(convexTrim, concaveTrim, support, out ribbons, out _);
            if (!hasSides || ribbons is null)
                return false;
            var outward = lower.Evaluate(.5).OffsetFrom(lower.Evaluate(0)).Dot(normal) < 0 ? normal : normal.Scale(-1);
            var axis = support.AlongConvexEdge.Subtract(normal.Scale(support.AlongConvexEdge.Dot(normal)));
            var common = new PlanarSurface3d(plane.Origin, axis, normal.Cross(axis));
            patches =
            [
                MixedCornerSurface3d.BuildOriented(new MixedCornerDefinition3d(convex, concave, common, [.. ribbons.AsSpan(0, 4)],
                    lowerParameters, RoundIndex: 0, TrimSide: 0, ConicSide: 2, Transposed: false, tolerance)
                    { IsChamfer = chamfer }, outward),
                MixedCornerSurface3d.BuildOriented(new MixedCornerDefinition3d(convex, concave, common, [.. ribbons.AsSpan(4)],
                    upperParameters, RoundIndex: 1, TrimSide: 2, ConicSide: 0, Transposed: false, tolerance)
                    { IsChamfer = chamfer }, outward),
            ];
            placement = located;
            return true;
        }
        catch (ArgumentException)
        {
            return false;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }
}
