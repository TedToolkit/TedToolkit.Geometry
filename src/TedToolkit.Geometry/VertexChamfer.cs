// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the prepared vertex cut from solidcore/src/vertex_chamfer.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A caller-identified edge incident to a chamfer corner.</summary>
/// <param name="Edge">The caller's edge identifier.</param>
/// <param name="FarEnd">The other vertex of a straight edge. A null value represents a curved or closed edge.</param>
public readonly record struct VertexChamferEdge(int Edge, Point3d? FarEnd);

/// <summary>The distances along the edges selected first by X alignment, then by Y alignment, then the remaining edge.</summary>
public readonly record struct VertexChamferDistances(double First, double Second, double Third)
{
    internal double Get(int index) => index switch { 0 => First, 1 => Second, _ => Third };
}

/// <summary>A prepared vertex and the edges and distances used to cut it.</summary>
public readonly record struct VertexChamferCorner(int Vertex, Point3d Pick, Point3d Location, ImmutableArray<VertexChamferEdge> Edges,
    VertexChamferDistances Distances);

/// <summary>A plane <c>Normal · p = Offset</c> whose half-space contains points satisfying <c>Normal · p ≤ Offset</c>.</summary>
public readonly record struct VertexChamferPlane(Vector3d Normal, double Offset);

/// <summary>The planned vertex cut and its tetrahedral cutting tool.</summary>
/// <param name="Vertex">The caller's vertex identifier.</param>
/// <param name="Edges">The edge identifiers in distance order.</param>
/// <param name="Points">The three points on the cutting plane in the same order.</param>
/// <param name="Plane">The cutting plane, with its normal pointing toward the corner.</param>
/// <param name="Tool">The four half-spaces of the cutting tool, beginning with the base on the cutting plane.</param>
/// <param name="Volume">The expected tetrahedral volume removed from a convex corner.</param>
/// <param name="Area">The area of the resulting triangle.</param>
public readonly record struct VertexChamferCut(int Vertex, ImmutableArray<int> Edges, ImmutableArray<Point3d> Points,
    VertexChamferPlane Plane, ImmutableArray<VertexChamferPlane> Tool, double Volume, double Area);

/// <summary>The first refusal in a vertex chamfer plan.</summary>
public enum VertexChamferRefusalKind
{
    /// <summary>The plan succeeded.</summary>
    None,
    /// <summary>The pick misses the vertex or its reach is invalid.</summary>
    NoVertex,
    /// <summary>The same vertex identifier occurs twice.</summary>
    Twice,
    /// <summary>The corner requires three incident edges.</summary>
    NotThreeEdges,
    /// <summary>An incident edge is curved or closed.</summary>
    Curved,
    /// <summary>An edge distance is nonfinite or nonpositive.</summary>
    Distance,
    /// <summary>The chamfer reaches or passes the end of an edge.</summary>
    TooLong,
    /// <summary>The incident directions fail to bound a spatial corner.</summary>
    Flat,
    /// <summary>Two chamfers meet or cross along a shared edge.</summary>
    Overlap,
}

/// <summary>The details associated with a refused corner.</summary>
public readonly record struct VertexChamferRefusal(VertexChamferRefusalKind Kind, Point3d? Vertex = null, Point3d? Pick = null,
    Point3d? OtherVertex = null, int? EdgeCount = null, double? Distance = null, double? OtherDistance = null, double? EdgeLength = null);

/// <summary>Plans a vertex cut from three straight edges and the requested chamfer distances.</summary>
public static class VertexChamfer
{
    private const double AxisTie = 1e-9;
    private const double MinimumRelativeCornerVolume = 1e-9;

    /// <summary>Plans each prepared corner in the input order or returns the first refusal.</summary>
    /// <param name="corners">The prepared corners.</param>
    /// <param name="pickReach">The largest permitted distance from a pick to its vertex.</param>
    /// <param name="cuts">The complete order-preserving plan on success.</param>
    /// <param name="refusal">The first invalid input or conflicting cut.</param>
    public static bool TryPlan(ReadOnlySpan<VertexChamferCorner> corners, double pickReach, out ImmutableArray<VertexChamferCut> cuts, out VertexChamferRefusal refusal)
    {
        cuts = [];
        refusal = default;
        var result = ImmutableArray.CreateBuilder<VertexChamferCut>(corners.Length);
        var vertices = new HashSet<int>();
        for (var index = 0; index < corners.Length; index++)
        {
            var corner = corners[index];
            for (var i = 0; i < 3; i++)
            {
                var distance = corner.Distances.Get(i);
                if (!(distance > 0 && double.IsFinite(distance)))
                {
                    refusal = new(VertexChamferRefusalKind.Distance, Distance: distance);
                    return false;
                }
            }
            if (!corner.Location.IsFinite || !corner.Pick.IsFinite || !(pickReach >= 0 && double.IsFinite(pickReach)))
            {
                refusal = new(VertexChamferRefusalKind.NoVertex, Pick: corner.Pick);
                return false;
            }
            if (!vertices.Add(corner.Vertex))
            {
                refusal = new(VertexChamferRefusalKind.Twice, Vertex: corner.Location);
                return false;
            }
            if (!TryCut(corner, pickReach, out var made, out refusal))
                return false;

            for (var previous = 0; previous < result.Count; previous++)
            {
                var prior = corners[previous];
                var cut = result[previous];
                for (var edge = 0; edge < made.Edges.Length; edge++)
                {
                    var priorIndex = cut.Edges.IndexOf(made.Edges[edge]);
                    if (priorIndex < 0)
                        continue;
                    var mine = corner.Distances.Get(edge);
                    var theirs = prior.Distances.Get(priorIndex);
                    var length = corner.Location.OffsetFrom(prior.Location).Length;
                    if (mine + theirs < length)
                        continue;
                    refusal = new(VertexChamferRefusalKind.Overlap, corner.Location, OtherVertex: prior.Location,
                        Distance: mine, OtherDistance: theirs, EdgeLength: length);
                    return false;
                }
            }
            result.Add(made);
        }
        cuts = result.MoveToImmutable();
        return true;
    }

    private static bool TryCut(VertexChamferCorner corner, double reach, out VertexChamferCut cut, out VertexChamferRefusal refusal)
    {
        cut = default;
        var at = corner.Location;
        if (corner.Pick.OffsetFrom(at).Length > reach)
        {
            refusal = new(VertexChamferRefusalKind.NoVertex, Pick: corner.Pick);
            return false;
        }
        var count = corner.Edges.IsDefault ? 0 : corner.Edges.Length;
        if (count != 3)
        {
            refusal = new(VertexChamferRefusalKind.NotThreeEdges, Vertex: at, EdgeCount: count);
            return false;
        }
        if (corner.Edges.Any(edge => !edge.FarEnd.HasValue))
        {
            refusal = new(VertexChamferRefusalKind.Curved, Vertex: at);
            return false;
        }

        refusal = new(VertexChamferRefusalKind.Flat, Vertex: at);
        Span<PreparedEdge> prepared = stackalloc PreparedEdge[3];
        for (var i = 0; i < prepared.Length; i++)
        {
            var edge = corner.Edges[i];
            var far = edge.FarEnd!.Value;
            if (!far.OffsetFrom(at).TryGetLengthAndDirection(out var length, out var unit))
                return false;
            prepared[i] = new(edge.Edge, far, unit, length);
        }
        Span<int> order = stackalloc int[3];
        OrderEdges(prepared, order);
        Span<Point3d> points = stackalloc Point3d[3];
        for (var i = 0; i < points.Length; i++)
        {
            var edge = prepared[order[i]];
            var distance = corner.Distances.Get(i);
            if (distance >= edge.Length)
            {
                refusal = new(VertexChamferRefusalKind.TooLong, Vertex: at, Distance: distance, EdgeLength: edge.Length);
                return false;
            }
            points[i] = at.Along(edge.FarEnd.OffsetFrom(at), distance / edge.Length);
        }
        var p0 = points[0];
        var p1 = points[1];
        var p2 = points[2];
        var volume = Math.Abs(p0.OffsetFrom(at).Dot(p1.OffsetFrom(at).Cross(p2.OffsetFrom(at))));
        var span = p1.OffsetFrom(p0).Cross(p2.OffsetFrom(p0));
        var distances = corner.Distances;
        if (!(volume > MinimumRelativeCornerVolume * distances.First * distances.Second * distances.Third) ||
            !double.IsFinite(volume) || !span.TryGetLengthAndDirection(out var doubleArea, out var normal) || !double.IsFinite(doubleArea))
            return false;
        if (normal.Dot(at.OffsetFrom(p0)) < 0)
            normal = normal.Scale(-1);
        var plane = new VertexChamferPlane(normal, normal.Dot(new Vector3d(p0.X, p0.Y, p0.Z)));
        if (!double.IsFinite(plane.Offset))
            return false;

        var centre = new Point3d((p0.X + p1.X + p2.X) / 3, (p0.Y + p1.Y + p2.Y) / 3, (p0.Z + p1.Z + p2.Z) / 3);
        var q0 = centre.Along(p0.OffsetFrom(centre), 2);
        var q1 = centre.Along(p1.OffsetFrom(centre), 2);
        var q2 = centre.Along(p2.OffsetFrom(centre), 2);
        var apex = at.Along(at.OffsetFrom(centre), .5);
        if (!TryGetHalfSpace(apex, q0, q1, q2, out var first) || !TryGetHalfSpace(apex, q1, q2, q0, out var second) ||
            !TryGetHalfSpace(apex, q2, q0, q1, out var third))
            return false;

        var toolPlane = new VertexChamferPlane(normal.Scale(-1), -plane.Offset);
        cut = new(corner.Vertex, [prepared[order[0]].Edge, prepared[order[1]].Edge, prepared[order[2]].Edge], [p0, p1, p2],
            plane, [toolPlane, first, second, third], volume / 6, doubleArea / 2);
        refusal = default;
        return true;
    }

    private static bool TryGetHalfSpace(Point3d a, Point3d b, Point3d c, Point3d inside, out VertexChamferPlane plane)
    {
        plane = default;
        if (!b.OffsetFrom(a).Cross(c.OffsetFrom(a)).TryNormalizeDirection(out var normal))
            return false;
        if (normal.Dot(inside.OffsetFrom(a)) > 0)
            normal = normal.Scale(-1);
        var offset = normal.Dot(new Vector3d(a.X, a.Y, a.Z));
        if (!double.IsFinite(offset))
            return false;
        plane = new(normal, offset);
        return true;
    }

    private static void OrderEdges(ReadOnlySpan<PreparedEdge> edges, Span<int> order)
    {
        const int all = 0b111;
        var remaining = all;
        for (var axis = 0; axis < 3; axis++)
        {
            double most = 0;
            for (var i = 0; i < edges.Length; i++)
                if ((remaining & (1 << i)) != 0)
                    most = Math.Max(most, Alignment(edges[i].Direction, axis));

            var best = -1;
            for (var i = 0; i < edges.Length; i++)
                if ((remaining & (1 << i)) != 0 && Alignment(edges[i].Direction, axis) >= most - AxisTie &&
                    (best < 0 || TieKey(edges[i]).CompareTo(TieKey(edges[best])) > 0))
                    best = i;
            order[axis] = best;
            remaining &= ~(1 << best);
        }
    }

    private static double Alignment(Vector3d direction, int axis) => Math.Abs(axis switch { 0 => direction.X, 1 => direction.Y, _ => direction.Z });

    private static ((long X, long Y, long Z) Absolute, (long X, long Y, long Z) Signed, (ulong X, ulong Y, ulong Z) End) TieKey(PreparedEdge edge)
    {
        var (x, y, z) = edge.Direction;
        var end = edge.FarEnd;
        return ((Grid(Math.Abs(x)), Grid(Math.Abs(y)), Grid(Math.Abs(z))), (Grid(x), Grid(y), Grid(z)),
            (OrderedBits(end.X), OrderedBits(end.Y), OrderedBits(end.Z)));
    }

    private static long Grid(double value) => (long)Math.Round(value / AxisTie, MidpointRounding.AwayFromZero);

    private static ulong OrderedBits(double value)
    {
        const ulong sign = 1UL << 63;
        var bits = BitConverter.DoubleToUInt64Bits(value);
        return (bits & sign) == 0 ? bits | sign : ~bits;
    }

    private readonly record struct PreparedEdge(int Edge, Point3d FarEnd, Vector3d Direction, double Length);
}
