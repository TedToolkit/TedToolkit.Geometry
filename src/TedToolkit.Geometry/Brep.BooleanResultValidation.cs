// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts boolean/api_brep.rs::solid_result_holds.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal void EnsureBooleanSolidResult(CancellationToken cancellationToken)
    {
        if (_faces.Length == 0)
            return;

        if (!_regions.Any(region => !region.IsVoid))
            throw new InvalidOperationException("The Boolean classification retained faces that bound no material.");

        var edgeUses = WalkEdgeUses();
        for (var i = 0; i < edgeUses.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (edgeUses[i] is not { Count: > 2 } uses ||
                !HasMoreThanTwoRadialFaces(CollectionsMarshal.AsSpan(uses)))
                continue;

            var edge = new BrepEdgeId(i);
            var radial = GetRadialEdgeUses(edge);
            var complete = radial.Length == uses.Count;
            foreach (var use in uses)
                complete &= radial.Contains(use);
            if (!complete)
                throw new InvalidOperationException($"The Boolean merge produced an incomplete radial cycle at edge {i}.");

            var order = CheckEdgeRadialOrder(edge, cancellationToken);
            if (order.Status == BrepEdgeRadialOrderStatus.OutOfOrder)
                throw new InvalidOperationException($"The Boolean merge placed a face in the wrong radial sector at edge {i}.");
            if (order.Status == BrepEdgeRadialOrderStatus.Unmeasured)
                throw new InvalidOperationException($"The Boolean merge could not measure the radial face order at edge {i}.");
        }
    }

    private static bool HasMoreThanTwoRadialFaces(ReadOnlySpan<BrepEdgeUseReference> uses)
    {
        if (uses.Length <= 2)
            return false;

        var first = uses[0].Face;
        BrepFaceId? second = null;
        foreach (var use in uses[1..])
        {
            if (use.Face == first)
                continue;
            if (second is null)
                second = use.Face;
            else if (use.Face != second.Value)
                return true;
        }
        return false;
    }
}
