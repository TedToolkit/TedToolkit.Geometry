// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cad-geom/src/placement3.rs and the arc/chord choice in SolidCraft's io/src/dxf3d.rs.

namespace TedToolkit.Geometry;

/// <summary>A wire segment in world coordinates, with an interior station for an accepted circular arc.</summary>
/// <param name="Start">The first station.</param>
/// <param name="Through">The point on the arc, or null for a straight chord.</param>
/// <param name="End">The last station.</param>
public readonly record struct SpatialArcPiece(Point3d Start, Point3d? Through, Point3d End);

/// <summary>Places elevated drawing geometry in space and prepares three-point arcs for a spatial wire.</summary>
public static class SpatialArcPlacement
{
    private const double Coincidence = 1e-12;

    /// <summary>Maps an object-coordinate point into the world using the arbitrary-axis convention.</summary>
    /// <param name="point">Local coordinates, with elevation in Z.</param>
    /// <param name="extrusion">The object normal. A missing, tiny or nonfinite direction defaults to positive Z.</param>
    /// <returns>The corresponding world position.</returns>
    public static Point3d ToWorld(Point3d point, Vector3d extrusion)
    {
        var length = Math.Sqrt(extrusion.LengthSquared);
        if (!(double.IsFinite(length) && length > Coincidence))
            return point;
        var z = extrusion.Divide(length);
        if (z.X == 0 && z.Y == 0 && z.Z > 0)
            return point;
        var up = Math.Abs(z.X) < 1d / 64 && Math.Abs(z.Y) < 1d / 64
            ? new Vector3d(0, 1, 0)
            : new Vector3d(0, 0, 1);
        var x = up.Cross(z);
        x = x.Divide(Math.Sqrt(x.LengthSquared));
        var y = z.Cross(x);
        return x.Scale(point.X).Add(y.Scale(point.Y)).Add(z.Scale(point.Z)).AsPoint();
    }

    /// <summary>Reads a counterclockwise object-plane arc or circle as spatial wire pieces.</summary>
    /// <param name="center">The local center including its elevation.</param>
    /// <param name="radius">The authored radius before unit conversion.</param>
    /// <param name="startDegrees">The first angle in degrees from local X.</param>
    /// <param name="endDegrees">The last angle. Equal angles give a circle. A smaller angle wraps through zero.</param>
    /// <param name="extrusion">The object normal.</param>
    /// <returns>Two halves for a full turn or one segment for a partial turn. Unusable arcs become chords
    /// where their ends are distinct. Invalid centers, invalid radii and collapsed pieces contribute nothing.</returns>
    public static SpatialArcPiece[] ReadArc(Point3d center, double radius, double startDegrees, double endDegrees,
        Vector3d extrusion)
    {
        if (!center.IsFinite || !(double.IsFinite(radius) && radius > Coincidence))
            return [];
        if (!(Sweep(startDegrees, endDegrees) >= 360 - 1e-9))
            return Piece(startDegrees, endDegrees) is { } arc ? [arc] : [];

        var first = Piece(startDegrees, startDegrees + 180);
        var second = Piece(startDegrees + 180, startDegrees + 360);
        if (first is not { } a)
            return second is { } half ? [half] : [];
        return second is { } b ? [a, b] : [a];

        static double Sweep(double from, double to) => to > from ? to - from : to - from + 360;

        SpatialArcPiece? Piece(double start, double end)
        {
            var turn = Sweep(start, end);
            return ReadThroughPoints(At(start), At(start + turn * .5), At(start + turn));
        }

        Point3d At(double degrees)
        {
            var (sin, cos) = Math.SinCos(degrees * (Math.PI / 180));
            return ToWorld(new(center.X + radius * cos, center.Y + radius * sin, center.Z), extrusion);
        }
    }

    /// <summary>Reads the segment departing from a vertex of an elevated planar polyline.</summary>
    /// <param name="from">The local starting vertex.</param>
    /// <param name="to">The local ending vertex at the same elevation.</param>
    /// <param name="bulge">The signed tangent of one quarter of the sweep. Positive values bow to the right.
    /// Zero and nonfinite values select a straight segment.</param>
    /// <param name="extrusion">The object normal.</param>
    /// <returns>The arc or its chord, or null for coincident vertices or a collapsed curved segment.</returns>
    public static SpatialArcPiece? ReadBulge(Point3d from, Point3d to, double bulge, Vector3d extrusion)
    {
        var a = ToWorld(from, extrusion);
        var b = ToWorld(to, extrusion);
        if (Coincident(a, b))
            return null;
        if (bulge == 0 || !double.IsFinite(bulge))
            return new(a, null, b);
        var dx = to.X - from.X;
        var dy = to.Y - from.Y;
        var chord = Math.Sqrt(dx * dx + dy * dy);
        if (double.IsNaN(chord) || chord <= Coincidence)
            return null;
        var sagitta = bulge * chord * .5;
        var middle = new Point3d((from.X + to.X) * .5 + sagitta * dy / chord,
            (from.Y + to.Y) * .5 - sagitta * dx / chord, from.Z);
        return ReadThroughPoints(a, ToWorld(middle, extrusion), b);
    }

    /// <summary>Checks three world positions against the spatial sketch's arc admission limits.</summary>
    /// <returns>The authored triple for an admissible arc, the endpoint chord for a rejected arc
    /// with distinct ends, or null for a collapsed segment.</returns>
    public static SpatialArcPiece? ReadThroughPoints(Point3d start, Point3d through, Point3d end)
    {
        if (TryCircle(start, through, end, out _, out _))
            return new(start, through, end);
        return Coincident(start, end) ? null : new(start, null, end);
    }

    private static bool Coincident(Point3d a, Point3d b) => Math.Sqrt(a.OffsetFrom(b).LengthSquared) <= Coincidence;

    private static bool TryCircle(Point3d start, Point3d through, Point3d end, out Point3d center, out Vector3d normal)
    {
        center = default;
        normal = default;
        var b = through.OffsetFrom(start);
        var c = end.OffsetFrom(start);
        var bb = b.LengthSquared;
        var cc = c.LengthSquared;
        if (bb < 1e-18 || cc < 1e-18)
            return false;
        var n = b.Cross(c);
        var nn = n.LengthSquared;
        if (nn < 1e-18 * bb * cc || !double.IsFinite(nn))
            return false;
        var offset = n.Cross(b).Scale(cc).Add(c.Cross(n).Scale(bb));
        center = start.Along(offset, .5 / nn);
        normal = n.Divide(Math.Sqrt(nn));
        var radius = Math.Sqrt(start.OffsetFrom(center).LengthSquared);
        return center.IsFinite && radius is > 1e-9 and < 1e9;
    }

    /// <summary>Returns both ends and any interior coordinate extrema on the directed arc.</summary>
    /// <returns>Extent stations in world coordinates. A chord contributes its ends. An unresolvable
    /// three-point input also contributes its through point.</returns>
    public static Point3d[] GetExtentPoints(SpatialArcPiece piece)
    {
        var (start, through, end) = piece;
        if (through is not { } middle)
            return [start, end];
        if (!TryCircle(start, middle, end, out var center, out var normal))
            return [start, end, middle];

        var u = start.OffsetFrom(center);
        var v = normal.Cross(u);
        var w = end.OffsetFrom(center);
        var sweep = DeterministicAtan2.Evaluate(u.Cross(w).Dot(normal), u.Dot(w));
        if (sweep <= 0)
            sweep += Math.Tau;
        var points = new List<Point3d>(8) { start, end };
        AddExtremes(u.X, v.X);
        AddExtremes(u.Y, v.Y);
        AddExtremes(u.Z, v.Z);
        return points.ToArray();

        void AddExtremes(double first, double second)
        {
            var t = DeterministicAtan2.Evaluate(second, first);
            Add(t);
            Add(t + Math.PI);
        }

        void Add(double angle)
        {
            if (angle < 0)
                angle += Math.Tau;
            if (angle >= Math.Tau)
                angle -= Math.Tau;
            if (angle < sweep)
            {
                var (sin, cos) = Math.SinCos(angle);
                points.Add(center.Along(u, cos).Along(v, sin));
            }
        }
    }

    /// <summary>Bounds the supplied world stations in XY, including arc extents when supplied by
    /// <see cref="GetExtentPoints"/>.</summary>
    /// <returns>The initial empty extent for an empty input.</returns>
    public static Bounds2d GetXYBounds(ReadOnlySpan<Point3d> points)
    {
        var bounds = Bounds2d.Empty;
        foreach (var point in points)
            bounds = bounds.Include(new(point.X, point.Y));
        return bounds;
    }

    /// <summary>Scales every coordinate about the world origin, including elevation.</summary>
    public static void Scale(Span<Point3d> points, double factor)
    {
        foreach (ref var point in points)
            point = new(point.X * factor, point.Y * factor, point.Z * factor);
    }

    /// <summary>Moves an XY pivot to the origin, turns about Z, scales all coordinates and translates in XY.</summary>
    /// <param name="points">The world positions to update.</param>
    /// <param name="pivot">The original XY pivot.</param>
    /// <param name="factor">The uniform scale, including elevation.</param>
    /// <param name="angleRadians">The counterclockwise turn in radians.</param>
    /// <param name="offset">The destination of the pivot.</param>
    public static void Place(Span<Point3d> points, Point2d pivot, double factor, double angleRadians, Point2d offset)
    {
        var (sin, cos) = Math.SinCos(angleRadians);
        foreach (ref var point in points)
        {
            var x = point.X - pivot.X;
            var y = point.Y - pivot.Y;
            point = new((x * cos - y * sin) * factor + offset.X, (x * sin + y * cos) * factor + offset.Y,
                point.Z * factor);
        }
    }
}
