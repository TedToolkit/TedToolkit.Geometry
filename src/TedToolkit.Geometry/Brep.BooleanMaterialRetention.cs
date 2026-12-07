// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the retained material-side test in boolean/merge/p4.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal static bool RetainsUnionMaterial(Brep result, ReadOnlySpan<BrepFaceUse> exteriorUses)
    {
        if (!result._regions.Any(region => !region.IsVoid))
            return false;
        if (exteriorUses.IsEmpty)
            return true;

        // Assembly carries face indices from the selected boundary into the rebuilt shells.
        // Each selected outward use has its input material side across from it.
        var material = ReadMaterialSides(result);
        foreach (var exterior in exteriorUses)
        {
            if ((uint)exterior.Face.Index >= material.Length)
                continue;
            if (material[exterior.Face.Index] is not { } side || side.IsReversed == exterior.IsReversed)
                return false;
        }
        return true;
    }
}
