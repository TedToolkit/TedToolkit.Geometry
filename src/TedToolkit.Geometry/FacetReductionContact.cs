// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's guarded triangle contacts in mesh_reduce/collision.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal readonly record struct FacetReductionTriangle((uint A, uint B, uint C) Indices, Vector3d A, Vector3d B, Vector3d C)
{
    internal Vector3d Point(int corner) => corner switch { 0 => A, 1 => B, _ => C };
    internal uint Index(int corner) => corner switch { 0 => Indices.A, 1 => Indices.B, _ => Indices.C };
    internal bool Contains(uint vertex) => Indices.A == vertex || Indices.B == vertex || Indices.C == vertex;
    internal bool HasDistinctIndices => Indices.A != Indices.B && Indices.B != Indices.C && Indices.C != Indices.A;
    internal bool IsFinite => A.IsFinite && B.IsFinite && C.IsFinite;
}

internal static partial class FacetReductionContact
{
    internal static bool Conflicts(FacetReductionTriangle a, FacetReductionTriangle b) => ClassifyContact(a, b) != false;

    internal static bool HasCertainArea(FacetReductionTriangle triangle)
    {
        for (var axis = 0; axis < 3; axis++)
            if (Orient2(triangle.A, triangle.B, triangle.C, axis) is 1 or -1)
                return true;
        return false;
    }

    private static bool? ClassifyContact(FacetReductionTriangle a, FacetReductionTriangle b)
    {
        if (!a.IsFinite || !b.IsFinite || !a.HasDistinctIndices || !b.HasDistinctIndices ||
            Projection(a) is not { } projectedA || Projection(b) is not { } projectedB)
            return null;
        var shared = 0;
        var oppositeA = 0;
        var oppositeB = 0;
        for (var i = 0; i < 3; i++)
        {
            var id = a.Index(i);
            if (b.Contains(id))
                shared++;
            else
                oppositeA = i;
            if (!a.Contains(b.Index(i)))
                oppositeB = i;
            for (var j = 0; j < 3; j++)
                if (id == b.Index(j) && a.Point(i) != b.Point(j))
                    return null;
        }
        if (shared == 3)
            return true;
        if (shared == 2)
        {
            if (Orient3(a.A, a.B, a.C, b.Point(oppositeB)) is not { } side)
                return null;
            if (side != 0)
                return false;
            var from = a.Point((oppositeA + 1) % 3);
            var to = a.Point((oppositeA + 2) % 3);
            if (Orient2(from, to, a.Point(oppositeA), projectedA) is not { } left ||
                Orient2(from, to, b.Point(oppositeB), projectedA) is not { } right || left == 0 || right == 0)
                return null;
            return left == right;
        }
        Span<int> aSides = stackalloc int[3];
        Span<int> bSides = stackalloc int[3];
        if (!CollectSides(a, b, aSides))
            return null;
        if (Separates(aSides, shared))
            return false;
        if (!CollectSides(b, a, bSides))
            return null;
        if (Separates(bSides, shared))
            return false;
        if (aSides is [0, 0, 0] && bSides is [0, 0, 0] && InFilterRange(a.A) && InFilterRange(a.B) && InFilterRange(a.C) &&
            InFilterRange(b.A) && InFilterRange(b.B) && InFilterRange(b.C))
        {
            var separatingEdge = CoplanarSeparated(a, b, projectedA);
            if (separatingEdge is not false)
                return separatingEdge is null ? null : false;
        }
        for (var i = 0; i < 3; i++)
        {
            var j = (i + 1) % 3;
            var hit = EdgeHits(a, i, j, b, projectedB, aSides[i], aSides[j]);
            if (hit is not false)
                return hit;
            hit = EdgeHits(b, i, j, a, projectedA, bSides[i], bSides[j]);
            if (hit is not false)
                return hit;
        }
        return false;
    }

    private static int? Projection(FacetReductionTriangle triangle)
    {
        for (var axis = 0; axis < 3; axis++)
        {
            if (Orient2(triangle.A, triangle.B, triangle.C, axis) is not { } orientation)
                return null;
            if (orientation != 0)
                return axis;
        }
        return null;
    }

    private static bool CollectSides(FacetReductionTriangle a, FacetReductionTriangle b, Span<int> sides)
    {
        for (var i = 0; i < sides.Length; i++)
        {
            if (b.Contains(a.Index(i)))
            {
                sides[i] = 0;
                continue;
            }
            if (Orient3(b.A, b.B, b.C, a.Point(i)) is not { } side)
                return false;
            sides[i] = side;
        }
        return true;
    }

    private static bool Separates(ReadOnlySpan<int> sides, int shared)
    {
        var zeros = 0;
        foreach (var side in sides)
            if (side == 0)
                zeros++;
        return zeros == shared && (!sides.Contains(1) || !sides.Contains(-1));
    }

    private static bool? CoplanarSeparated(FacetReductionTriangle a, FacetReductionTriangle b, int axis)
    {
        var first = TestSides(a, b, axis);
        return first is false ? TestSides(b, a, axis) : first;

        static bool? TestSides(FacetReductionTriangle outer, FacetReductionTriangle other, int axis)
        {
            for (var i = 0; i < 3; i++)
            {
                var j = (i + 1) % 3;
                var (a, b) = (outer.Point(i), outer.Point(j));
                if (Orient2(a, b, outer.Point((i + 2) % 3), axis) is not { } inside || inside == 0)
                    return null;
                var separated = true;
                for (var k = 0; k < 3; k++)
                {
                    if (Orient2(a, b, other.Point(k), axis) is not { } side)
                        return null;
                    var index = other.Index(k);
                    if (side == inside || side == 0 && index != outer.Index(i) && index != outer.Index(j))
                    {
                        separated = false;
                        break;
                    }
                }
                if (separated)
                    return true;
            }
            return false;
        }
    }

    private static bool? EdgeHits(FacetReductionTriangle start, int from, int to, FacetReductionTriangle triangle,
        int axis, int sideA, int sideB)
    {
        if (sideA * sideB > 0)
            return false;
        if (sideA == 0 && sideB == 0)
        {
            if (!triangle.Contains(start.Index(from)) && PointInside(start.Point(from), triangle, axis) is not false ||
                !triangle.Contains(start.Index(to)) && PointInside(start.Point(to), triangle, axis) is not false)
                return true;
            for (var j = 0; j < 3; j++)
            {
                var hit = CoplanarEdgesHit(start, from, to, triangle, j, (j + 1) % 3, axis);
                if (hit is not false)
                    return hit;
            }
            return false;
        }
        if (sideA == 0 || sideB == 0)
        {
            var on = sideA == 0 ? from : to;
            return !triangle.Contains(start.Index(on)) ? PointInside(start.Point(on), triangle, axis) : false;
        }
        var a = start.Point(from);
        var b = start.Point(to);
        return Orient3(a, b, triangle.A, triangle.B) is { } u &&
            Orient3(a, b, triangle.B, triangle.C) is { } v && Orient3(a, b, triangle.C, triangle.A) is { } w
            ? SameSide(u, v, w)
            : null;
    }

    private static bool? PointInside(Vector3d point, FacetReductionTriangle triangle, int axis) =>
        Orient2(triangle.A, triangle.B, point, axis) is { } a &&
        Orient2(triangle.B, triangle.C, point, axis) is { } b && Orient2(triangle.C, triangle.A, point, axis) is { } c
            ? SameSide(a, b, c)
            : null;

    private static bool SameSide(int a, int b, int c) => a >= 0 && b >= 0 && c >= 0 || a <= 0 && b <= 0 && c <= 0;

    private static bool? CoplanarEdgesHit(FacetReductionTriangle left, int start, int end, FacetReductionTriangle right,
        int from, int to, int axis)
    {
        var (a, b, c, d) = (left.Point(start), left.Point(end), right.Point(from), right.Point(to));
        if (Orient2(a, b, c, axis) is not { } first || Orient2(a, b, d, axis) is not { } second ||
            Orient2(c, d, a, axis) is not { } third || Orient2(c, d, b, axis) is not { } fourth)
            return null;
        if (first * second > 0 || third * fourth > 0)
            return false;
        var (i, j, k, l) = (left.Index(start), left.Index(end), right.Index(from), right.Index(to));
        var sharedStart = i == k || i == l;
        var sharedEnd = j == k || j == l;
        if (first != 0 || second != 0 || third != 0 || fourth != 0)
            return sharedStart == sharedEnd;
        var component = (axis + 1) % 3;
        if (Component(a, component) == Component(b, component))
            component = (axis + 2) % 3;
        if (Component(a, component) == Component(b, component))
            return null;
        var (a0, a1, b0, b1) = (Component(a, component), Component(b, component), Component(c, component), Component(d, component));
        var low = Math.Max(Math.Min(a0, a1), Math.Min(b0, b1));
        var high = Math.Min(Math.Max(a0, a1), Math.Max(b0, b1));
        if (low > high || sharedStart && sharedEnd)
            return false;
        if (sharedStart != sharedEnd && low == high)
            return (sharedEnd ? a1 : a0) != low;
        return true;
    }
}
