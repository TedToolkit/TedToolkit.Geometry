// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts chamfer_sides and the three-plane mitre in SolidCore.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static bool TryCreateNamedMitreBevel(ChamferFacetEdge edge, ChamferFacetEdge previous, ChamferFacetEdge next,
        BrepFaceId previousFace, BrepFaceId nextFace, ReadOnlySpan<BrepChamferPreparation> named, double tolerance,
        out PlanarCellSupport bevel, out double setback)
    {
        bevel = default;
        setback = 0;
        foreach (var item in named)
        {
            if (item.Edge != edge.Id)
                continue;
            if (item.Definition is not SetbackChamfer { FirstDistance: var first, SecondDistance: var second } ||
                !(item.FirstSupport == previousFace && item.SecondSupport == nextFace ||
                  item.FirstSupport == nextFace && item.SecondSupport == previousFace))
                return false;

            // In the oriented fan the previous edge lies on the first boundary of the bevel's
            // wedge. Its own direction supplies the setback on that support, independent of edge order.
            var (a, b) = item.FirstSupport == previousFace ? (first, second) : (second, first);
            if (!(a < previous.Length - tolerance && b < next.Length - tolerance) ||
                Math.Abs(edge.Direction.Dot(previous.Direction)) > CrossingEndAngularRoundoff ||
                Math.Abs(edge.Direction.Dot(next.Direction)) > CrossingEndAngularRoundoff)
                return false;

            var towardsA = previous.Direction.Subtract(edge.Direction.Scale(previous.Direction.Dot(edge.Direction)));
            var towardsB = next.Direction.Subtract(edge.Direction.Scale(next.Direction.Dot(edge.Direction)));
            if (!towardsA.TryNormalizeDirection(out var sideA) || !towardsB.TryNormalizeDirection(out var sideB))
                return false;
            setback = Math.Max(a, b);
            var chord = sideB.Scale(b / setback).Subtract(sideA.Scale(a / setback));
            if (!chord.Cross(edge.Direction).TryNormalizeDirection(out var normal))
                return false;
            var level = normal.Dot(sideA.Scale(a));
            if (!(Math.Abs(level) > tolerance) || Math.Abs(normal.Dot(sideB.Scale(b)) - level) > tolerance / 16)
                return false;
            bevel = level < 0 ? new(normal, level, true) : new(normal.Scale(-1), -level, true);
            return true;
        }
        return false;
    }
}
