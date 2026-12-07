// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's faceted_exchange/difference.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal enum FacetDifferenceStatus
{
    Unchanged,
    Facets,
    Invalid,
    Limit,
}

internal static partial class FacetDifference
{
    private readonly record struct Plane(Vector3d Normal, double At)
    {
        internal Plane Reverse() => new(Normal.Scale(-1), -At);
    }

    private sealed class Piece(Plane plane, List<Vector3d> corners)
    {
        internal Plane Plane { get; private set; } = plane;
        internal List<Vector3d> Corners { get; } = corners;

        internal void Reverse()
        {
            Plane = Plane.Reverse();
            Corners.Reverse();
        }
    }

    private sealed class WorkLimitException : Exception
    {
    }

    internal static FacetDifferenceStatus Subtract(ReadOnlySpan<Point3d> leftPoints, ReadOnlySpan<(uint A, uint B, uint C)> leftFaces,
        ReadOnlySpan<Point3d> rightPoints, ReadOnlySpan<(uint A, uint B, uint C)> rightFaces, double tolerance, long cornerBudget,
        out Point3d[] positions, out (uint A, uint B, uint C)[] triangles)
    {
        positions = [];
        triangles = [];
        if (!(tolerance > 0 && double.IsFinite(tolerance)) || cornerBudget < 0 ||
            !TryGetBounds(leftPoints, out var left) || !TryGetBounds(rightPoints, out var right))
            return FacetDifferenceStatus.Invalid;
        if (leftPoints.IsEmpty || rightPoints.IsEmpty || !Overlap(left, right, tolerance))
            return FacetDifferenceStatus.Unchanged;

        var origin = (left.Min.OffsetFrom(default).Add(left.Max.OffsetFrom(default))).Divide(2).AsPoint();
        try
        {
            var work = new Work(cornerBudget, tolerance);
            if (!TryMakePieces(leftPoints, leftFaces, origin, out var piecesA))
                return FacetDifferenceStatus.Invalid;
            var a = new Tree(piecesA, work);
            if (!TryMakePieces(rightPoints, rightFaces, origin, out var piecesB))
                return FacetDifferenceStatus.Invalid;
            var b = new Tree(piecesB, work);

            a.Invert();
            a.ClipAgainst(b, work);
            b.ClipAgainst(a, work);
            b.Invert();
            b.ClipAgainst(a, work);
            b.Invert();
            a.Add(b.GetFaces(), work);
            a.Invert();
            (positions, triangles) = Triangulate(a, origin);
            return FacetDifferenceStatus.Facets;
        }
        catch (WorkLimitException)
        {
            return FacetDifferenceStatus.Limit;
        }
    }

    private static (Point3d[] Points, (uint A, uint B, uint C)[] Triangles) Triangulate(Tree tree, Point3d origin)
    {
        var points = new List<Point3d>();
        var triangles = new List<(uint, uint, uint)>();
        foreach (var piece in tree.GetFaces())
        {
            var start = (uint)points.Count;
            if ((long)points.Count + piece.Corners.Count > Array.MaxLength ||
                (long)triangles.Count + piece.Corners.Count - 2 > Array.MaxLength)
                throw new WorkLimitException();
            foreach (var corner in piece.Corners)
                points.Add(origin.Along(corner, 1));
            for (uint k = 2; k < piece.Corners.Count; k++)
                triangles.Add((start, start + k - 1, start + k));
        }
        return (points.ToArray(), triangles.ToArray());
    }

    private static bool TryMakePieces(ReadOnlySpan<Point3d> points, ReadOnlySpan<(uint A, uint B, uint C)> triangles,
        Point3d origin, out List<Piece> pieces)
    {
        pieces = [];
        foreach (var (a, b, c) in triangles)
        {
            if (a >= points.Length || b >= points.Length || c >= points.Length)
                return false;
            var (first, second, third) = (points[(int)a].OffsetFrom(origin), points[(int)b].OffsetFrom(origin), points[(int)c].OffsetFrom(origin));
            var normal = second.Subtract(first).Cross(third.Subtract(first));
            var length = Math.Sqrt(normal.LengthSquared);
            if (!double.IsFinite(length))
                return false;
            if (length < 1e-9)
                continue;
            normal = normal.Divide(length);
            pieces.Add(new(new Plane(normal, normal.Dot(first)), [first, second, third]));
        }
        return true;
    }

    private static bool TryGetBounds(ReadOnlySpan<Point3d> points, out (Point3d Min, Point3d Max) bounds)
    {
        bounds = default;
        if (points.IsEmpty)
            return true;
        var low = points[0];
        var high = low;
        foreach (var point in points)
        {
            if (!point.IsFinite)
                return false;
            low = new(Math.Min(low.X, point.X), Math.Min(low.Y, point.Y), Math.Min(low.Z, point.Z));
            high = new(Math.Max(high.X, point.X), Math.Max(high.Y, point.Y), Math.Max(high.Z, point.Z));
        }
        bounds = (low, high);
        return true;
    }

    private static bool Overlap((Point3d Min, Point3d Max) a, (Point3d Min, Point3d Max) b, double tolerance) =>
        b.Min.X < a.Max.X - tolerance && b.Max.X > a.Min.X + tolerance &&
        b.Min.Y < a.Max.Y - tolerance && b.Max.Y > a.Min.Y + tolerance &&
        b.Min.Z < a.Max.Z - tolerance && b.Max.Z > a.Min.Z + tolerance;
}
