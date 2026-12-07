// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts SmTrimmingTools::FindOuterLoops and SmPointSequence::PointContainment, USD BRep v1.0.2.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Oriented planar curve loops grouped into outer boundaries and their immediate holes.</summary>
public sealed class PlanarRegionGrouping
{
    private readonly int[] _regionLoopCounts;
    private readonly int[] _sourceLoopIndices;
    private readonly double[] _signedAreas;

    internal PlanarRegionGrouping(CurveLoopOrdering loops, int[] regionLoopCounts, int[] sourceLoopIndices, double[] signedAreas,
        int[] parentLoopIndices)
    {
        Loops = loops;
        _regionLoopCounts = regionLoopCounts;
        _sourceLoopIndices = sourceLoopIndices;
        _signedAreas = signedAreas;
        ParentLoopIndices = parentLoopIndices;
    }

    /// <summary>Gets the curve traversals and loop sizes in region order.</summary>
    public CurveLoopOrdering Loops { get; }

    /// <summary>Gets the number of loops in each region, starting with its outer boundary.</summary>
    public ReadOnlySpan<int> RegionLoopCounts => _regionLoopCounts;

    /// <summary>Gets the original loop index of each loop in the grouped order.</summary>
    public ReadOnlySpan<int> SourceLoopIndices => _sourceLoopIndices;

    /// <summary>Gets the signed area of each projected polyline, positive for outer boundaries and negative for holes.</summary>
    public ReadOnlySpan<double> SignedAreas => _signedAreas;

    internal int[] ParentLoopIndices { get; }
}

public static partial class CurveLoops
{
    /// <summary>Groups ordered planar loops by containment and orients their curve traversals.</summary>
    /// <param name="curves">The curves in the same input order used to obtain <paramref name="ordering"/>.</param>
    /// <param name="ordering">The loops and reference plane returned by <see cref="TryOrder"/>.</param>
    /// <param name="regions">The grouped loops on success, otherwise null.</param>
    /// <param name="tolerance">The positive distance for boundary classification, in model units.</param>
    /// <remarks>
    /// Containment and crossing checks use projected tessellations. Even containment depths form outer boundaries
    /// and odd depths form holes. Outer boundaries run counterclockwise about the plane normal.
    /// </remarks>
    /// <returns>True when each loop bounds a region or hole and the projected boundaries have consistent containment.</returns>
    public static bool TryGroupPlanarRegions(ReadOnlySpan<BSplineCurve?> curves, CurveLoopOrdering ordering,
        [NotNullWhen(true)] out PlanarRegionGrouping? regions, double tolerance = 1e-5)
    {
        ArgumentNullException.ThrowIfNull(ordering);
        regions = null;
        var planeTolerance = tolerance * 1000;
        if (curves.Length != ordering.Curves.Length || !(tolerance > 0 && double.IsFinite(planeTolerance)))
            return false;

        var plane = ordering.Plane;
        var reference = Math.Abs(plane.Normal.X) < .8 ? new Vector3d(1, 0, 0) : new Vector3d(0, 1, 0);
        if (!Frame3d.TryCreateFromStep(plane.Origin, plane.Normal, reference, out var frame))
            return false;

        var joinTolerance = Math.Max(tolerance, HalfSize(ordering.Bounds).Scale(.001).Length);
        var loops = new ProjectedLoop[ordering.CurveCounts.Length];
        try
        {
            var offset = 0;
            for (var i = 0; i < loops.Length; i++)
            {
                var count = ordering.CurveCounts[i];
                if (!TryProjectLoop(curves, ordering.Curves.Slice(offset, count), offset, frame, tolerance,
                        joinTolerance, planeTolerance, out loops[i]))
                    return false;
                offset += count;
            }
        }
        catch (ArithmeticException)
        {
            return false;
        }

        // A containing simple loop always has a larger area than the loop it contains.
        var byArea = Enumerable.Range(0, loops.Length).OrderByDescending(index => Math.Abs(loops[index].Area)).ToArray();
        var parents = new int[loops.Length];
        var depths = new int[loops.Length];
        Array.Fill(parents, -1);
        for (var i = 1; i < byArea.Length; i++)
        {
            var child = byArea[i];
            for (var j = i - 1; j >= 0; j--)
            {
                var enclosing = byArea[j];
                if (!TryClassifyLoop(loops[child], loops[enclosing], tolerance, out var inside))
                    return false;
                if (inside && parents[child] < 0)
                {
                    parents[child] = enclosing;
                    depths[child] = depths[enclosing] + 1;
                }
            }
        }

        regions = GroupLoops(ordering, loops, byArea, parents, depths);
        return true;
    }

    private static bool TryProjectLoop(ReadOnlySpan<BSplineCurve?> curves, ReadOnlySpan<OrientedCurveIndex> uses, int offset,
        Frame3d frame, double tolerance, double joinTolerance, double planeTolerance, out ProjectedLoop projected)
    {
        projected = default;
        var vertices = new List<Point2d>();
        var normal = frame.ZAxis;
        var first = default(Point3d);
        var previous = default(Point3d);
        foreach (var use in uses)
        {
            var curve = curves[use.CurveIndex];
            if (curve is null)
                return false;
            var samples = curve.Tessellate(new(AngleRadians: Math.PI / 12, MinimumSegments: 2));
            if (samples.Length < 2)
                return false;
            if (use.Reversed)
                Array.Reverse(samples);
            if (vertices.Count == 0)
                first = samples[0].Point;
            else if (!(samples[0].Point.OffsetFrom(previous).Length < joinTolerance))
                return false;

            for (var i = 0; i < samples.Length; i++)
            {
                if (samples[i].StartsPolyline && i != (use.Reversed ? samples.Length - 1 : 0))
                    return false;
                var point = samples[i].Point;
                if (!(Math.Abs(point.OffsetFrom(frame.Origin).Dot(normal)) < planeTolerance))
                    return false;
                var uv = frame.DropToPlane(point);
                if (!double.IsFinite(uv.X) || !double.IsFinite(uv.Y))
                    return false;
                if (vertices.Count == 0 || Distance(vertices[^1], uv) > tolerance)
                    vertices.Add(uv);
            }
            previous = samples[^1].Point;
        }
        if (!(previous.OffsetFrom(first).Length < joinTolerance))
            return false;
        if (vertices.Count > 1 && Distance(vertices[0], vertices[^1]) <= tolerance)
            vertices.RemoveAt(vertices.Count - 1);
        if (vertices.Count < 3)
            return false;

        var edges = new PlanarSegment[vertices.Count];
        var bounds = new Bounds2d(vertices[0]);
        for (var i = 0; i < edges.Length; i++)
        {
            var a = vertices[i];
            var b = vertices[(i + 1) % edges.Length];
            var length = Distance(a, b);
            if (!(length > 0 && double.IsFinite(length)))
                return false;
            edges[i] = new(a, b, length);
            bounds = bounds.Include(a);
        }
        var area = GetArea(vertices);
        if (area == 0 || !double.IsFinite(area))
            return false;
        for (var i = 0; i < edges.Length - 1; i++)
        {
            for (var j = i + 1; j < edges.Length; j++)
            {
                var consecutive = j == i + 1 || (i == 0 && j == edges.Length - 1);
                if (SegmentsConflict(edges[i], edges[j], tolerance))
                    return false;
                if (consecutive)
                    continue;
                var a = edges[i];
                var b = edges[j];
                if (ContainsInterior(a, b.Start, tolerance) || ContainsInterior(a, b.End, tolerance) ||
                    ContainsInterior(b, a.Start, tolerance) || ContainsInterior(b, a.End, tolerance))
                    return false;
                if (Distance(a.Start, b.Start) <= tolerance &&
                    AlternatesAtContact(edges[i == 0 ? edges.Length - 1 : i - 1], a, edges[j - 1], b))
                    return false;
            }
        }
        projected = new(offset, uses.Length, edges, bounds, area);
        return true;
    }

    private static bool ContainsInterior(PlanarSegment segment, Point2d vertex, double tolerance)
    {
        if (!segment.Bounds.Contains(vertex, tolerance) || Math.Abs(segment.SignedDistance(vertex)) > tolerance)
            return false;
        var coordinate = segment.Coordinate(vertex);
        return coordinate > tolerance && coordinate < segment.Length - tolerance;
    }

    private static bool AlternatesAtContact(PlanarSegment beforeA, PlanarSegment a, PlanarSegment beforeB, PlanarSegment b)
    {
        var start = Reverse(beforeA.Direction);
        var end = Angle(a.Direction);
        var first = Angle(Reverse(beforeB.Direction));
        var second = Angle(b.Direction);
        return first > 0 && first < end && second > end || second > 0 && second < end && first > end;

        static Vector2d Reverse(Vector2d direction) => new(-direction.X, -direction.Y);

        double Angle(Vector2d ray)
        {
            var angle = Math.Atan2(start.Cross(ray), start.Dot(ray));
            return angle < 0 ? angle + Math.Tau : angle;
        }
    }

    private static double GetArea(List<Point2d> vertices)
    {
        var origin = vertices[0];
        var previous = vertices[1];
        var doubled = 0d;
        for (var i = 2; i < vertices.Count; i++)
        {
            var current = vertices[i];
            doubled += (previous.X - origin.X) * (current.Y - origin.Y) -
                       (previous.Y - origin.Y) * (current.X - origin.X);
            previous = current;
        }
        return doubled * .5;
    }

    private static bool TryClassifyLoop(ProjectedLoop candidate, ProjectedLoop container, double tolerance, out bool inside)
    {
        inside = false;
        if (!BoundsMeet(candidate.Bounds, container.Bounds, tolerance))
            return true;
        for (var i = 0; i < candidate.Edges.Length; i++)
        {
            var edge = candidate.Edges[i];
            var beforeEdge = candidate.Edges[i == 0 ? candidate.Edges.Length - 1 : i - 1];
            for (var j = 0; j < container.Edges.Length; j++)
            {
                var boundary = container.Edges[j];
                var beforeBoundary = container.Edges[j == 0 ? container.Edges.Length - 1 : j - 1];
                if (SegmentsConflict(edge, boundary, tolerance) ||
                    CrossesAtVertex(edge, beforeBoundary, boundary, tolerance) ||
                    CrossesAtVertex(boundary, beforeEdge, edge, tolerance))
                    return false;
            }
        }

        var outside = false;
        foreach (var edge in candidate.Edges)
        {
            // Chord midpoints also classify loops whose sampled vertices touch the enclosing boundary.
            AddClassification(Classify(edge.Start, container, tolerance), ref inside, ref outside);
            var midpoint = new Point2d(edge.Start.X * .5 + edge.End.X * .5, edge.Start.Y * .5 + edge.End.Y * .5);
            AddClassification(Classify(midpoint, container, tolerance), ref inside, ref outside);
            if (inside && outside)
                return false;
        }
        return inside || outside;
    }

    private static int Classify(Point2d point, ProjectedLoop loop, double tolerance)
    {
        if (!loop.Bounds.Contains(point, tolerance))
            return -1;
        var winding = 0;
        foreach (var edge in loop.Edges)
        {
            var distance = edge.SignedDistance(point);
            if (Math.Abs(distance) <= tolerance && edge.Contains(point, tolerance))
                return 0;
            if (edge.Start.Y <= point.Y)
            {
                if (edge.End.Y > point.Y && distance > 0)
                    winding++;
            }
            else if (edge.End.Y <= point.Y && distance < 0)
                winding--;
        }
        return winding == 0 ? -1 : 1;
    }

    private static void AddClassification(int classification, ref bool inside, ref bool outside)
    {
        inside |= classification > 0;
        outside |= classification < 0;
    }

    private static bool SegmentsConflict(PlanarSegment a, PlanarSegment b, double tolerance)
    {
        if (!BoundsMeet(a.Bounds, b.Bounds, tolerance))
            return false;
        var b0 = a.SignedDistance(b.Start);
        var b1 = a.SignedDistance(b.End);
        var a0 = b.SignedDistance(a.Start);
        var a1 = b.SignedDistance(a.End);
        if (Math.Abs(b0) <= tolerance && Math.Abs(b1) <= tolerance && Math.Abs(a0) <= tolerance && Math.Abs(a1) <= tolerance)
        {
            var from = a.Coordinate(b.Start);
            var to = a.Coordinate(b.End);
            var overlap = Math.Min(a.Length, Math.Max(from, to)) - Math.Max(0, Math.Min(from, to));
            if (overlap > tolerance)
                return true;
        }
        return OppositeSides(b0, b1, tolerance) && OppositeSides(a0, a1, tolerance);
    }

    private static bool OppositeSides(double first, double last, double tolerance) =>
        (first > tolerance && last < -tolerance) || (last > tolerance && first < -tolerance);

    private static bool CrossesAtVertex(PlanarSegment segment, PlanarSegment incoming, PlanarSegment outgoing, double tolerance)
    {
        var vertex = outgoing.Start;
        return ContainsInterior(segment, vertex, tolerance) &&
            OppositeSides(segment.SignedDistance(incoming.Start), segment.SignedDistance(outgoing.End), tolerance);
    }

    private static bool BoundsMeet(Bounds2d a, Bounds2d b, double tolerance) =>
        a.Min.X - tolerance <= b.Max.X && b.Min.X - tolerance <= a.Max.X &&
        a.Min.Y - tolerance <= b.Max.Y && b.Min.Y - tolerance <= a.Max.Y;

    private static PlanarRegionGrouping GroupLoops(CurveLoopOrdering ordering, ProjectedLoop[] loops, int[] byArea,
        int[] parents, int[] depths)
    {
        var uses = new OrientedCurveIndex[ordering.Curves.Length];
        var counts = new int[loops.Length];
        var inputIndices = new int[loops.Length];
        var areas = new double[loops.Length];
        var groupCounts = new List<int>();
        var nextLoop = 0;
        var nextCurve = 0;
        foreach (var index in byArea)
        {
            if ((depths[index] & 1) != 0)
                continue;
            var firstLoop = nextLoop;
            AddLoop(index, hole: false);
            for (var j = 0; j < loops.Length; j++)
                if (parents[j] == index)
                    AddLoop(j, hole: true);
            groupCounts.Add(nextLoop - firstLoop);
        }
        var groupedIndices = new int[loops.Length];
        for (var i = 0; i < inputIndices.Length; i++)
            groupedIndices[inputIndices[i]] = i;
        var groupedParents = Array.ConvertAll(inputIndices, index => parents[index] < 0 ? -1 : groupedIndices[parents[index]]);
        return new(new(uses, counts, ordering.Plane, ordering.Bounds), [.. groupCounts], inputIndices, areas, groupedParents);

        void AddLoop(int index, bool hole)
        {
            var loop = loops[index];
            var reverse = hole == (loop.Area > 0);
            counts[nextLoop] = loop.Count;
            inputIndices[nextLoop] = index;
            areas[nextLoop++] = reverse ? -loop.Area : loop.Area;
            var source = ordering.Curves.Slice(loop.Offset, loop.Count);
            for (var i = 0; i < source.Length; i++)
            {
                var use = source[reverse ? source.Length - 1 - i : i];
                uses[nextCurve++] = reverse ? use with { Reversed = !use.Reversed } : use;
            }
        }
    }

    private static double Distance(Point2d a, Point2d b) => double.Hypot(a.X - b.X, a.Y - b.Y);

    private readonly record struct ProjectedLoop(int Offset, int Count, PlanarSegment[] Edges, Bounds2d Bounds, double Area);

    private readonly struct PlanarSegment(Point2d start, Point2d end, double length)
    {
        private readonly double _dx = (end.X - start.X) / length;
        private readonly double _dy = (end.Y - start.Y) / length;
        internal Point2d Start { get; } = start;
        internal Point2d End { get; } = end;
        internal double Length { get; } = length;
        internal Vector2d Direction => new(_dx, _dy);
        internal Bounds2d Bounds { get; } = new(start, end);

        internal double SignedDistance(Point2d point) => _dx * (point.Y - Start.Y) - _dy * (point.X - Start.X);
        internal double Coordinate(Point2d point) => _dx * (point.X - Start.X) + _dy * (point.Y - Start.Y);
        internal bool Contains(Point2d point, double tolerance)
        {
            var coordinate = Coordinate(point);
            return coordinate >= -tolerance && coordinate <= Length + tolerance;
        }
    }
}
