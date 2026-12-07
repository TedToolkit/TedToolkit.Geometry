// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/curve_sweep.rs.

namespace TedToolkit.Geometry;

public static partial class SweptCuttingSheet3d
{
    /// <summary>Computes projected signed area. Positive is counterclockwise about the unit direction.</summary>
    /// <param name="points">The ordered polyline with its first point repeated at the end.</param>
    /// <param name="unitDirection">The unit projection axis, oriented toward the observer.</param>
    public static double GetSignedProjectedArea(ReadOnlySpan<Point3d> points, Vector3d unitDirection)
    {
        var area = 0d;
        for (var i = 1; i < points.Length - 1; i++)
            area += points[i].OffsetFrom(points[0]).Cross(points[i + 1].OffsetFrom(points[0])).Dot(unitDirection);
        return area * .5;
    }

    /// <summary>Finds the orientation of a simple closed polyline in the plane perpendicular to the sweep.</summary>
    /// <param name="points">The closed polyline, including the repeated endpoint, with 4 to 8,192 points.</param>
    /// <param name="direction">The view axis, normalized by the operation.</param>
    /// <param name="counterclockwise">Whether the loop turns counterclockwise about the view axis, on success.</param>
    /// <returns>True for a simple projected loop with nonnegligible area. Projected self-contacts and crossings refuse orientation.</returns>
    public static bool TryGetLoopOrientation(ReadOnlySpan<Point3d> points, Vector3d direction, out bool counterclockwise)
    {
        counterclockwise = false;
        if (points.Length is < 4 or > 8192 || !direction.TryUnitize(out var normal))
            return false;
        var axis = Math.Abs(normal.X) < .9 ? new Vector3d(1, 0, 0) : new Vector3d(0, 1, 0);
        if (!axis.Subtract(normal.Scale(axis.Dot(normal))).TryNormalizeDirection(out var u))
            return false;
        var v = normal.Cross(u);
        var projected = new Vector2d[points.Length];
        var size = 0d;
        for (var i = 0; i < points.Length; i++)
        {
            var delta = points[i].OffsetFrom(points[0]);
            var vertex = new Vector2d(delta.Dot(u), delta.Dot(v));
            if (!double.IsFinite(vertex.MaximumMagnitude))
                return false;
            projected[i] = vertex;
            size = Math.Max(size, vertex.MaximumMagnitude);
        }
        var area = GetSignedProjectedArea(points, normal);
        var crossTolerance = GeometricTolerance * size * size;
        if (!(double.IsFinite(area) && Math.Abs(area) > crossTolerance))
            return false;

        var positionTolerance = GeometricTolerance * size;
        var squaredTolerance = positionTolerance * positionTolerance;
        var edges = new List<ProjectedEdge>(points.Length - 1);
        var previous = projected[0];
        for (var i = 1; i < projected.Length; i++)
        {
            var edge = new ProjectedEdge(previous, projected[i]);
            if (edge.Offset.LengthSquared <= squaredTolerance)
                continue;
            edges.Add(edge);
            previous = projected[i];
        }
        for (var i = 0; i < edges.Count; i++)
        for (var j = i + 2; j < edges.Count; j++)
        {
            if (i == 0 && j == edges.Count - 1)
                continue;
            var a = edges[i];
            var b = edges[j];
            if ((Opposite(a.Side(b.Start), a.Side(b.End)) && Opposite(b.Side(a.Start), b.Side(a.End))) ||
                a.Contains(b.Start, positionTolerance) || a.Contains(b.End, positionTolerance) ||
                b.Contains(a.Start, positionTolerance) || b.Contains(a.End, positionTolerance))
                return false;
        }
        counterclockwise = area > 0;
        return true;

        bool Opposite(double first, double second) =>
            (first > crossTolerance && second < -crossTolerance) || (first < -crossTolerance && second > crossTolerance);
    }

    private readonly record struct ProjectedEdge
    {
        internal ProjectedEdge(Vector2d start, Vector2d end)
        {
            Start = start;
            End = end;
            Offset = Difference(end, start);
            Length = Offset.Length;
        }

        internal Vector2d Start { get; }
        internal Vector2d End { get; }
        internal Vector2d Offset { get; }
        private double Length { get; }

        internal double Side(Vector2d point) => Offset.Cross(Difference(point, Start));

        internal bool Contains(Vector2d point, double tolerance)
        {
            var delta = Difference(point, Start);
            var margin = tolerance * Length;
            var along = Offset.Dot(delta);
            return Math.Abs(Offset.Cross(delta)) <= margin && along >= -margin && along <= Length * Length + margin;
        }

        private static Vector2d Difference(Vector2d first, Vector2d second) => new(first.X - second.X, first.Y - second.Y);
    }
}
