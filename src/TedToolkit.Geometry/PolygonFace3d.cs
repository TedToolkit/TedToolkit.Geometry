// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts planar loop containment and hole handling in query/poly.rs.

namespace TedToolkit.Geometry;

/// <summary>A planar polygon with an oriented outer boundary and optional holes.</summary>
public sealed class PolygonFace3d
{
    private readonly Vector3d _xAxis;
    private readonly Vector3d _yAxis;
    private readonly Point2d[] _outer;
    private readonly Point2d[][] _holes;

    /// <summary>Copies the boundary loops and prepares them for planar point queries.</summary>
    /// <param name="outer">The ordered vertices of the outer loop, whose winding gives the unit normal.</param>
    /// <param name="holes">The ordered vertices of each hole. Either winding is accepted.</param>
    /// <param name="tolerance">The finite nonnegative planarity and boundary tolerance in model units.</param>
    /// <remarks>Consecutive vertices and the last and first vertices form edges. Supply simple loops
    /// with the holes inside the outer boundary and disjoint from one another.</remarks>
    /// <exception cref="ArgumentException">A loop has fewer than three vertices, has zero area,
    /// or contains coordinates outside the supported finite plane.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or nonfinite.</exception>
    public PolygonFace3d(ReadOnlySpan<Point3d> outer, IEnumerable<ReadOnlyMemory<Point3d>>? holes = null,
        double tolerance = 1e-5)
    {
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (!TryGetAreaDirection(outer, out var normal) ||
            !Frame3d.TryCreateAxes(normal, null, out normal, out _xAxis, out _yAxis))
            throw new ArgumentException("The outer loop must enclose a finite area.", nameof(outer));

        Tolerance = tolerance;
        Plane = new(outer[0], normal);
        var bounds = Bounds3d.Empty;
        _outer = ProjectLoop(outer, nameof(outer), outer.Length != 3, ref bounds);
        var projectedHoles = new List<Point2d[]>();
        if (holes is not null)
            foreach (var hole in holes)
            {
                if (!TryGetAreaDirection(hole.Span, out _))
                    throw new ArgumentException("A hole must enclose a finite area.", nameof(holes));
                projectedHoles.Add(ProjectLoop(hole.Span, nameof(holes), checkPlane: true, ref bounds));
            }
        _holes = projectedHoles.ToArray();
        Bounds = bounds;
    }

    /// <summary>Gets the supporting plane and its unit normal oriented by the outer loop.</summary>
    public Plane3d Plane { get; }

    /// <summary>Gets the axis-aligned extent of the supplied vertices before tolerance padding.</summary>
    public Bounds3d Bounds { get; }

    /// <summary>Gets the planarity and projected boundary tolerance in model units.</summary>
    public double Tolerance { get; }

    /// <summary>Tests whether the point lies within the plane tolerance and projects onto the face.</summary>
    /// <remarks>The outer and hole boundaries belong to the face. Hole interiors are excluded.</remarks>
    /// <exception cref="ArgumentException">The point is nonfinite.</exception>
    public bool Contains(Point3d point)
    {
        if (!point.IsFinite)
            throw new ArgumentException("A finite point is required.", nameof(point));
        var relative = point.OffsetFrom(Plane.Origin);
        return Math.Abs(relative.Dot(Plane.Normal)) <= Tolerance && ContainsProjection(relative);
    }

    internal bool ContainsProjection(Vector3d relative)
    {
        var point = Project(relative);
        if (!double.IsFinite(point.X) || !double.IsFinite(point.Y) || Classify(_outer, point) == Location.Outside)
            return false;
        foreach (var hole in _holes)
            if (Classify(hole, point) == Location.Inside)
                return false;
        return true;
    }

    private Point2d[] ProjectLoop(ReadOnlySpan<Point3d> vertices, string parameter, bool checkPlane, ref Bounds3d bounds)
    {
        var projected = new Point2d[vertices.Length];
        for (var index = 0; index < vertices.Length; index++)
        {
            var point = vertices[index];
            var relative = point.OffsetFrom(Plane.Origin);
            var planar = Project(relative);
            if (!double.IsFinite(planar.X) || !double.IsFinite(planar.Y) ||
                checkPlane && !(Math.Abs(relative.Dot(Plane.Normal)) <= Tolerance))
                throw new ArgumentException("The loop must lie in the supporting plane within tolerance.", parameter);
            projected[index] = planar;
            bounds = bounds.Include(point);
        }
        return projected;
    }

    private Point2d Project(Vector3d relative) => new(relative.Dot(_xAxis), relative.Dot(_yAxis));

    internal static bool TryGetAreaDirection(ReadOnlySpan<Point3d> vertices, out Vector3d normal)
    {
        normal = default;
        if (vertices.Length < 3)
            return false;
        var origin = vertices[0];
        var scale = 0d;
        foreach (var vertex in vertices)
            scale = Math.Max(scale, vertex.OffsetFrom(origin).MaximumMagnitude);
        if (!(scale > 0 && double.IsFinite(scale)))
            return false;

        // Accumulate signed area around a local origin so concave corners cancel with the correct sign.
        var area = default(Vector3d);
        var previous = vertices[1].OffsetFrom(origin).Divide(scale);
        for (var index = 2; index < vertices.Length; index++)
        {
            var next = vertices[index].OffsetFrom(origin).Divide(scale);
            area = area.Add(previous.Cross(next));
            previous = next;
        }
        return area.TryNormalizeDirection(out normal);
    }

    private Location Classify(Point2d[] loop, Point2d point)
    {
        var winding = 0;
        var start = loop[^1];
        foreach (var end in loop)
        {
            var edge = end.OffsetFrom(start);
            var length = double.Hypot(edge.X, edge.Y);
            var relative = point.OffsetFrom(start);
            if (length > 0)
            {
                var unit = new Vector2d(edge.X / length, edge.Y / length);
                var along = unit.Dot(relative);
                var side = unit.Cross(relative);
                var boundaryDistance = along < 0 ? double.Hypot(relative.X, relative.Y)
                    : along > length ? double.Hypot(point.X - end.X, point.Y - end.Y) : Math.Abs(side);
                if (boundaryDistance <= Tolerance)
                    return Location.Boundary;
                // Half-open crossings count a shared endpoint only once.
                if (start.Y <= point.Y && end.Y > point.Y && side > 0)
                    winding++;
                else if (end.Y <= point.Y && start.Y > point.Y && side < 0)
                    winding--;
            }
            start = end;
        }
        return winding == 0 ? Location.Outside : Location.Inside;
    }

    private enum Location { Outside, Boundary, Inside }
}
