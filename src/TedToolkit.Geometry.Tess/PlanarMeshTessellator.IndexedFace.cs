// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts hole bridging and ear clipping in nurbs-grid-mesh/src/planar.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Tess;

public static partial class PlanarMeshTessellator
{
    /// <summary>Triangulates a planar face with optional holes using the original spatial vertex indices.</summary>
    /// <param name="vertices">The shared positions referenced by the boundary loops.</param>
    /// <param name="outline">The outer loop in the desired face orientation.</param>
    /// <param name="holes">Disjoint inner loops. Their input winding is immaterial.</param>
    /// <returns>Triangles wound with the outline, with no new vertices.</returns>
    /// <remarks>Loops are expected to be simple and coplanar. They may omit or repeat the closing index.
    /// Holes are connected by bridges during triangulation and the output area is checked against the loops.</remarks>
    /// <exception cref="ArgumentNullException">The positions or outline are null.</exception>
    /// <exception cref="ArgumentException">A loop has insufficient vertices, references an invalid position,
    /// encloses insufficient area, or cannot be triangulated.</exception>
    public static ImmutableArray<PlanarMeshTriangle> TriangulateFace(IReadOnlyList<Point3d> vertices,
        IReadOnlyList<int> outline, IReadOnlyList<IReadOnlyList<int>>? holes = null)
    {
        ArgumentNullException.ThrowIfNull(vertices);
        ArgumentNullException.ThrowIfNull(outline);
        var outer = ReadLoop(outline, vertices, nameof(outline));
        var inner = holes is null ? [] : holes.Select(hole => ReadLoop(hole, vertices, nameof(holes))).ToArray();
        var chart = ProjectFace(vertices, outer, inner);
        var ring = new List<int>(outer);
        var expected = SignedArea(outer, chart);
        if (!(expected > IndexedAreaTolerance))
            throw new ArgumentException("The projected outer loop is degenerate.", nameof(outline));
        foreach (var hole in inner)
        {
            var area = SignedArea(hole, chart);
            if (!(Math.Abs(area) > IndexedAreaTolerance))
                throw new ArgumentException("A projected hole is degenerate.", nameof(holes));
            if (area > 0)
                Array.Reverse(hole);
            expected -= Math.Abs(area);
        }
        if (!(expected > 0))
            throw new ArgumentException("The holes exceed the area of the outer loop.", nameof(holes));
        foreach (var hole in inner)
            ring = BridgeHole(ring, hole, inner, chart);

        var triangles = EarClip(ring, chart);
        var areaSum = 0d;
        foreach (var (a, b, c) in triangles)
            areaSum += .5 * Math.Abs(Cross(chart[a], chart[b], chart[c]));
        if (Math.Abs(areaSum - expected) > expected * 1e-9 + IndexedAreaTolerance)
            throw new ArgumentException("The triangulated area does not agree with the boundary loops.", nameof(outline));
        return triangles;
    }

    // The chart has unit bounding-box diagonal.
    private const double IndexedPositionTolerance = 1e-9;
    private const double IndexedAreaTolerance = 1e-12;

    private static int[] ReadLoop(IReadOnlyList<int>? source, IReadOnlyList<Point3d> points, string argument)
    {
        if (source is null)
            throw new ArgumentException("A boundary loop is missing.", argument);
        var count = source.Count;
        if (count > 1 && source[0] == source[count - 1])
            count--;
        if (count < 3)
            throw new ArgumentException("Each boundary loop needs at least three vertices.", argument);
        var loop = new int[count];
        for (var i = 0; i < count; i++)
        {
            var index = source[i];
            if ((uint)index >= (uint)points.Count || !points[index].IsFinite)
                throw new ArgumentException("A loop references a missing or nonfinite vertex.", argument);
            loop[i] = index;
        }
        return loop;
    }

    private static Dictionary<int, Point2d> ProjectFace(IReadOnlyList<Point3d> vertices, int[] outer, int[][] holes)
    {
        var origin = vertices[outer[0]];
        var offsets = new Dictionary<int, Vector3d>();
        var scale = 0d;
        foreach (var index in outer.Concat(holes.SelectMany(hole => hole)))
        {
            var offset = vertices[index].OffsetFrom(origin);
            scale = Math.Max(scale, offset.MaximumMagnitude);
            offsets.TryAdd(index, offset);
        }
        if (!(scale > 0 && double.IsFinite(scale)))
            throw new ArgumentException("The face has no finite spatial extent.", nameof(vertices));
        var normal = default(Vector3d);
        for (var i = 0; i < outer.Length; i++)
            normal = normal.Add(offsets[outer[i]].Divide(scale).Cross(offsets[outer[(i + 1) % outer.Length]].Divide(scale)));
        if (!normal.TryNormalizeDirection(out var unitNormal))
            throw new ArgumentException("The outline has no plane normal.", nameof(outer));
        var reference = Math.Abs(unitNormal.X) < .9 ? new Vector3d(1, 0, 0) : new Vector3d(0, 1, 0);
        _ = reference.Cross(unitNormal).TryNormalizeDirection(out var axisU);
        var axisV = unitNormal.Cross(axisU);
        var chart = new Dictionary<int, Point2d>(offsets.Count);
        var (minX, minY) = (double.PositiveInfinity, double.PositiveInfinity);
        var (maxX, maxY) = (double.NegativeInfinity, double.NegativeInfinity);
        foreach (var (index, offset) in offsets)
        {
            var unit = offset.Divide(scale);
            var u = unit.Dot(axisU);
            var v = unit.Dot(axisV);
            chart.Add(index, new(u, v));
            minX = Math.Min(minX, u);
            minY = Math.Min(minY, v);
            maxX = Math.Max(maxX, u);
            maxY = Math.Max(maxY, v);
        }
        var diagonal = double.Hypot(maxX - minX, maxY - minY);
        if (!(diagonal > 0))
            throw new ArgumentException("The projected face has no extent.", nameof(vertices));
        foreach (var index in offsets.Keys)
        {
            var point = chart[index];
            chart[index] = new(point.X / diagonal, point.Y / diagonal);
        }
        return chart;
    }

    private static double SignedArea(IReadOnlyList<int> ring, Dictionary<int, Point2d> chart)
    {
        var area = 0d;
        var a = chart[ring[^1]];
        foreach (var index in ring)
        {
            var b = chart[index];
            area += a.X * b.Y - a.Y * b.X;
            a = b;
        }
        return area * .5;
    }

    private static List<int> BridgeHole(List<int> ring, int[] hole, int[][] holes, Dictionary<int, Point2d> chart)
    {
        var start = 0;
        for (var i = 1; i < hole.Length; i++)
        {
            var a = chart[hole[i]];
            var b = chart[hole[start]];
            if (a.X > b.X + IndexedPositionTolerance || Math.Abs(a.X - b.X) <= IndexedPositionTolerance && a.Y > b.Y)
                start = i;
        }
        var tip = hole[start];
        var target = chart[tip];
        var candidates = Enumerable.Range(0, ring.Count).OrderBy(i => chart[ring[i]].DistanceSquaredTo(target));
        foreach (var index in candidates)
        {
            if (!Visible(ring[index], tip, ring, holes, chart))
                continue;
            var result = new List<int>(ring.Count + hole.Length + 2);
            result.AddRange(ring.GetRange(0, index + 1));
            result.AddRange(hole.AsSpan(start));
            result.AddRange(hole.AsSpan(0, start));
            result.Add(tip);
            result.AddRange(ring.GetRange(index, ring.Count - index));
            return result;
        }
        throw new ArgumentException("A hole has no visible vertex on the boundary ring.", nameof(holes));
    }

    private static bool Visible(int first, int last, List<int> ring, int[][] holes, Dictionary<int, Point2d> chart)
    {
        var a = chart[first];
        var b = chart[last];
        var midpoint = new Point2d((a.X + b.X) * .5, (a.Y + b.Y) * .5);
        if (Same(a, b) || !Contains(midpoint, ring) || holes.Any(hole => Contains(midpoint, hole)))
            return false;
        return Clear(ring) && holes.All(Clear);

        bool Contains(Point2d point, IReadOnlyList<int> polygon)
        {
            var inside = false;
            var c = chart[polygon[^1]];
            foreach (var index in polygon)
            {
                var d = chart[index];
                if ((c.Y > point.Y) != (d.Y > point.Y) &&
                    point.X < c.X + (point.Y - c.Y) / (d.Y - c.Y) * (d.X - c.X))
                    inside = !inside;
                c = d;
            }
            return inside;
        }

        bool Clear(IReadOnlyList<int> polygon)
        {
            var c = chart[polygon[^1]];
            foreach (var index in polygon)
            {
                var d = chart[index];
                if (!Same(c, a) && !Same(c, b) && !Same(d, a) && !Same(d, b) && Intersects(a, b, c, d))
                    return false;
                c = d;
            }
            return true;
        }
    }

    private static bool Intersects(Point2d a, Point2d b, Point2d c, Point2d d)
    {
        const double crossTolerance = IndexedPositionTolerance * IndexedPositionTolerance * 1e-3;
        var (o1, o2, o3, o4) = (Cross(a, b, c), Cross(a, b, d), Cross(c, d, a), Cross(c, d, b));
        return Opposite(o1, o2) && Opposite(o3, o4) || OnSegment(a, c, d, o3) || OnSegment(b, c, d, o4) ||
            OnSegment(c, a, b, o1) || OnSegment(d, a, b, o2);

        static bool Opposite(double x, double y) => x > crossTolerance && y < -crossTolerance || x < -crossTolerance && y > crossTolerance;
        static bool OnSegment(Point2d p, Point2d below, Point2d above, double cross)
        {
            var reach = Math.Sqrt(crossTolerance);
            return Math.Abs(cross) <= crossTolerance &&
                p.X >= Math.Min(below.X, above.X) - reach && p.X <= Math.Max(below.X, above.X) + reach &&
                p.Y >= Math.Min(below.Y, above.Y) - reach && p.Y <= Math.Max(below.Y, above.Y) + reach;
        }
    }

    private static ImmutableArray<PlanarMeshTriangle> EarClip(List<int> ring, Dictionary<int, Point2d> chart)
    {
        var triangles = ImmutableArray.CreateBuilder<PlanarMeshTriangle>(ring.Count - 2);
        while (ring.Count > 3)
        {
            var best = -1;
            var fewest = int.MaxValue;
            for (var i = 0; i < ring.Count; i++)
            {
                var a = chart[ring[(i + ring.Count - 1) % ring.Count]];
                var b = chart[ring[i]];
                var c = chart[ring[(i + 1) % ring.Count]];
                if (Same(a, b) || Same(b, c) || Cross(a, b, c) <= IndexedAreaTolerance)
                    continue;
                var blocked = 0;
                foreach (var index in ring)
                {
                    var p = chart[index];
                    if (!Same(p, a) && !Same(p, b) && !Same(p, c) && Cross(a, b, p) >= -IndexedAreaTolerance &&
                        Cross(b, c, p) >= -IndexedAreaTolerance && Cross(c, a, p) >= -IndexedAreaTolerance)
                        blocked++;
                    if (blocked >= fewest)
                        break;
                }
                if (blocked < fewest)
                    (best, fewest) = (i, blocked);
                if (fewest == 0)
                    break;
            }
            if (best < 0)
                throw new ArgumentException("The boundary ring cannot be triangulated.", nameof(ring));
            triangles.Add(new(ring[(best + ring.Count - 1) % ring.Count], ring[best], ring[(best + 1) % ring.Count]));
            ring.RemoveAt(best);
        }
        if (!(Cross(chart[ring[0]], chart[ring[1]], chart[ring[2]]) > 0))
            throw new ArgumentException("The final triangle has no positive area.", nameof(ring));
        triangles.Add(new(ring[0], ring[1], ring[2]));
        return triangles.MoveToImmutable();
    }

    private static bool Same(Point2d a, Point2d b) => a.DistanceSquaredTo(b) <= IndexedPositionTolerance * IndexedPositionTolerance;
    private static double Cross(Point2d a, Point2d b, Point2d c) => PlanarSegment.Cross(b.OffsetFrom(a), c.OffsetFrom(a));
}
