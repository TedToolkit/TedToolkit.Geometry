// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the mixed corner boundary graph in SolidCore's blend/fillet_corner/topology/mixed.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

internal enum MixedCornerEdge
{
    ConvexTrim, ConvexWall, SeamBelowVertex, Inflection, SeamAboveVertex, ConcaveWall, ConcaveTrim,
}

internal static partial class MixedRoundCorner
{
    // The six free edges become the attachment boundary when the corner is inserted into a body.
    // Keep the rail stations so the round and wall trims can start at the same vertices.
    internal static bool TryPrepareTopology(BSplineSurface convex, BSplineSurface concave, MixedCornerSupportFrame support,
        Point3d crossingSeed, double tolerance, [NotNullWhen(true)] out Brep? corner, out MixedRoundCornerPlacement placement,
        bool chamfer = false)
    {
        corner = null;
        placement = default;
        if (!TryCreateMixedPatches(convex, concave, support, crossingSeed, tolerance, out var patches, out var located, chamfer))
            return false;

        var lower = patches[0];
        var upper = patches[1];
        BrepVertex[] vertices = [new(located.Convex.Crossing.Point), new(located.Convex.TrimEnd.Point),
            new(located.Convex.SeamEnd.Point), new(support.Vertex), new(located.Concave.SeamEnd.Point),
            new(located.Concave.TrimEnd.Point)];
        var edges = new BrepEdge[7];
        if (!AddEdge(MixedCornerEdge.ConvexTrim, lower, 0, 0, 1) ||
            !AddEdge(MixedCornerEdge.ConvexWall, lower, 3, 1, 2) ||
            !AddEdge(MixedCornerEdge.SeamBelowVertex, lower, 1, 3, 2) ||
            !AddEdge(MixedCornerEdge.Inflection, lower, 2, 0, 3) ||
            !AddEdge(MixedCornerEdge.SeamAboveVertex, upper, 3, 3, 4) ||
            !AddEdge(MixedCornerEdge.ConcaveWall, upper, 1, 5, 4) ||
            !AddEdge(MixedCornerEdge.ConcaveTrim, upper, 2, 0, 5))
            return false;

        var lowerLoop = CreateLoop(lower, MixedCornerEdge.ConvexTrim, MixedCornerEdge.SeamBelowVertex,
            MixedCornerEdge.Inflection, MixedCornerEdge.ConvexWall);
        var upperLoop = CreateLoop(upper, MixedCornerEdge.Inflection, MixedCornerEdge.ConcaveWall,
            MixedCornerEdge.ConcaveTrim, MixedCornerEdge.SeamAboveVertex);
        if (lower.Transposed != upper.Transposed)
            return false;

        BrepFace[] faces = [CreateFace(lower, new(0)), CreateFace(upper, new(1))];
        corner = new(vertices, edges, [lowerLoop, upperLoop], faces,
            [new(new(0), [new(new(0), false), new(new(1), false), new(new(0), true), new(new(1), true)])],
            [new(true, [new(0)])]);
        placement = located;
        return true;

        bool AddEdge(MixedCornerEdge id, MixedCornerSurface3d patch, int side, int start, int end)
        {
            if (!patch.Definition.Ribbons[side].Boundary.TryToBSplineCurve(out var curve))
                return false;
            var interval = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
            if (!(curve.Evaluate(interval.Min).OffsetFrom(vertices[start].Point).Length <= tolerance) ||
                !(curve.Evaluate(interval.Max).OffsetFrom(vertices[end].Point).Length <= tolerance))
                return false;
            edges[(int)id] = new(curve, interval, new(start), new(end));
            return true;
        }
    }

    private static BrepFace CreateFace(MixedCornerSurface3d patch, BrepLoopId loop) =>
        new(patch.Surface, [loop], firstSideIsReversed: false, surfaceLabel: new MixedCornerFaceLabel(patch.Definition));

    private static BrepLoop CreateLoop(MixedCornerSurface3d patch, MixedCornerEdge c0, MixedCornerEdge c1,
        MixedCornerEdge d0, MixedCornerEdge d1)
    {
        var x = new Point3d(0, 0, 0);
        var y = new Point3d(1, 0, 0);
        var z = new Point3d(1, 1, 0);
        var w = new Point3d(0, 1, 0);
        if (patch.Transposed)
            (y, w) = (w, y);
        var bottom = Use(c0, x, y);
        var top = Use(c1, w, z);
        var left = Use(d0, x, w);
        var right = Use(d1, y, z);
        return patch.Transposed
            ? new(new BrepEdgeUse[] { left, top, Reverse(right), Reverse(bottom) })
            : new(new BrepEdgeUse[] { bottom, right, Reverse(top), Reverse(left) });

        static BrepEdgeUse Use(MixedCornerEdge edge, Point3d a, Point3d b) =>
            new(new((int)edge), false, new LineSegment3d(a, b));
        static BrepEdgeUse Reverse(BrepEdgeUse use) => use with { IsReversed = true };
    }
}
