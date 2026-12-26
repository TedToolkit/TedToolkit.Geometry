// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cad-geom/src/{aabb2,profile}.rs, drawing/cutting_line.rs,
// drawing_view_hatch.rs and feature-drawing/src/section_reach.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Which side of the directed cutting line is retained.</summary>
public enum DrawingSectionSide
{
    /// <summary>The side to the left of each segment.</summary>
    Left,
    /// <summary>The side to the right of each segment.</summary>
    Right,
}

/// <summary>The cutting planes, section axes and retained region for a full or half section.</summary>
/// <remarks>The cutting line uses the parent view's plane coordinates in millimetres.
/// The section basis keeps the parent's origin. Each cutting plane instead starts on its own leg.</remarks>
public sealed class DrawingSectionView
{
    private const double Limit = 1e12;
    private const double Square = 1e-9;
    private readonly ImmutableArray<Point2d> _line;
    private readonly DrawingSectionSide _side;

    private DrawingSectionView(ImmutableArray<Point2d> line, DrawingSectionSide side, Frame3d basis,
        ImmutableArray<Frame3d> planes, Vector2d arrows) =>
        (_line, _side, Basis, Planes, Arrows) = (line, side, basis, planes, arrows);

    /// <summary>The section's viewing frame, quarter-turned around the first cutting direction.</summary>
    public Frame3d Basis { get; }

    /// <summary>The ordered cutting planes, each normal pointing toward the retained side.</summary>
    public ImmutableArray<Frame3d> Planes { get; }

    /// <summary>The unit arrow direction on the parent view.</summary>
    public Vector2d Arrows { get; }

    /// <summary>Whether the first leg turns at a corner. Only a full section also marks the last end.</summary>
    public bool IsHalf => _line.Length == 3;

    /// <summary>Reads a two-point full cut or a three-point half cut turning away from its arrows.</summary>
    /// <param name="parent">The orthonormal frame of the parent view.</param>
    /// <param name="line">The cutting points in parent coordinates, at most 10¹² mm from either coordinate axis.</param>
    /// <param name="side">The direction of the arrows relative to traversal.</param>
    /// <returns>The section geometry in the model and parent view frames.</returns>
    /// <exception cref="ArgumentException">The frame or side is invalid, an edge is shorter than 10⁻⁶ mm,
    /// or a half cut misses a square turn by more than 10⁻⁹ in cosine or turns toward the arrows.</exception>
    public static DrawingSectionView Create(Frame3d parent, ReadOnlySpan<Point2d> line, DrawingSectionSide side)
    {
        if (!parent.IsValid() || !parent.Origin.IsFinite)
            throw new ArgumentException("The parent view requires a finite orthonormal frame.", nameof(parent));
        if (side is not (DrawingSectionSide.Left or DrawingSectionSide.Right))
            throw new ArgumentOutOfRangeException(nameof(side));
        if (line.Length is not (2 or 3))
            throw new ArgumentException("A full cut has two points and a half cut has three.", nameof(line));
        foreach (var point in line)
            if (!InRange(point))
                throw new ArgumentException("Cut coordinates must be finite and within 10¹² mm.", nameof(line));

        var first = line[1].OffsetFrom(line[0]);
        if (first.Length < 1e-6)
            throw new ArgumentException("The first leg must be at least 10⁻⁶ mm long.", nameof(line));
        var left = side == DrawingSectionSide.Left;
        if (line.Length == 3)
        {
            var second = line[2].OffsetFrom(line[1]);
            if (second.Length < 1e-6 || Math.Abs(first.Dot(second) / (first.Length * second.Length)) > Square ||
                (first.Cross(second) > 0) == left)
                throw new ArgumentException("A half cut turns a square corner away from the arrows.", nameof(line));
        }

        var along = first * (1 / first.Length);
        var arrows = left ? new Vector2d(-along.Y, along.X) : new Vector2d(along.Y, -along.X);
        var direction = World(along);
        var normal = parent.XAxis.Cross(parent.YAxis);
        var depth = normal.Scale(left ? -1 : 1);
        var horizontal = direction.Scale(along.X).Add(normal.Scale(arrows.X));
        var vertical = direction.Scale(along.Y).Add(normal.Scale(arrows.Y));
        if (!Frame3d.TryCreate(parent.Origin, horizontal, vertical, out var basis))
            throw new ArgumentException("The section frame cannot be represented.", nameof(parent));

        var planes = ImmutableArray.CreateBuilder<Frame3d>(line.Length - 1);
        for (var i = 1; i < line.Length; i++)
        {
            var origin = parent.EvaluatePlane(line[i - 1]);
            var leg = World(line[i].OffsetFrom(line[i - 1]));
            if (!Frame3d.TryCreate(origin, leg, depth, out var plane))
                throw new ArgumentException("The cutting plane cannot be represented.", nameof(line));
            planes.Add(plane);
        }
        return new([.. line], side, basis, planes.MoveToImmutable(), arrows);

        Vector3d World(Vector2d v) => parent.XAxis.Scale(v.X).Add(parent.YAxis.Scale(v.Y));
    }

    /// <summary>Extends both ends of the line to a surrounding square and closes it on the arrows' side.</summary>
    /// <param name="around">The parent's model bounds, in parent plane coordinates.</param>
    /// <returns>The anticlockwise cutter loop, extending past the bounds. A square half cut keeps three quadrants.</returns>
    /// <exception cref="ArgumentException">The bounds are inverted, nonfinite or outside ±10¹² mm.</exception>
    public PlanarProfileLoop GetKeptLoop(Bounds2d around)
    {
        if (!around.IsValid || !InRange(around.Min) || !InRange(around.Max))
            throw new ArgumentException("Supply ordered finite corners within 10¹² mm.", nameof(around));
        var points = _line.ToArray();
        if (_side == DrawingSectionSide.Right)
            Array.Reverse(points);
        foreach (var point in points)
            around = around.Include(point);
        var centre = around.Midpoint;
        var half = double.Hypot(around.Width, around.Height) + 1;
        var (start, startAt) = Exit(points[0], points[0].OffsetFrom(points[1]));
        var (end, endAt) = Exit(points[^1], points[^1].OffsetFrom(points[^2]));
        List<Point2d> loop = [start, .. points, end];
        var span = Ahead(startAt);
        (double At, Vector2d Offset)[] corners =
            [(2, new(half, half)), (4, new(-half, half)), (6, new(-half, -half)), (8, new(half, -half))];
        foreach (var corner in corners.OrderBy(c => Ahead(c.At * half)))
        {
            var distance = Ahead(corner.At * half);
            if (distance > 0 && distance < span)
                loop.Add(centre.Along(corner.Offset, 1));
        }

        var lines = ImmutableArray.CreateBuilder<PlanarProfileSegment>(loop.Count);
        for (var i = 0; i < loop.Count; i++)
            lines.Add(new ProfileLine(loop[i], loop[(i + 1) % loop.Count]));
        return new(lines.MoveToImmutable());

        double Ahead(double at) => Modulo(at - endAt, 8 * half);

        (Point2d Point, double At) Exit(Point2d from, Vector2d way)
        {
            var unit = way * (1 / double.Hypot(way.X, way.Y));
            var horizontal = Reach(from.X, unit.X, centre.X);
            var vertical = Reach(from.Y, unit.Y, centre.Y);
            var local = from.Along(unit, Math.Min(horizontal, vertical)).OffsetFrom(centre);
            if (horizontal <= vertical)
                return unit.X > 0 ? (new(centre.X + half, centre.Y + local.Y), half + local.Y)
                    : (new(centre.X - half, centre.Y + local.Y), 5 * half - local.Y);
            return unit.Y > 0 ? (new(centre.X + local.X, centre.Y + half), 3 * half - local.X)
                : (new(centre.X + local.X, centre.Y - half), 7 * half + local.X);

            double Reach(double p, double component, double origin) =>
                component == 0 ? double.PositiveInfinity : (origin + Math.CopySign(half, component) - p) / component;
        }
    }

    /// <summary>Tests the first leg's cap plane and the original body's reach before classifying a projected cut face.</summary>
    /// <remarks>The return plane of a half cut is seen edge-on. The caller supplies the exposed face after excluding
    /// material belonging to an original wall, using the cutting operation's history.</remarks>
    public bool IsCutFace(Bounds3d original, Frame3d outwardFace, double tolerance)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(tolerance);
        var plane = Planes[0];
        var normal = plane.ZAxis;
        var size = original.Size;
        var reach = (size.X * Math.Abs(normal.X) + size.Y * Math.Abs(normal.Y) + size.Z * Math.Abs(normal.Z)) * .5;
        return original.IsValid && original.Midpoint.OffsetFrom(plane.Origin).Dot(normal) - reach < -tolerance &&
            outwardFace.ZAxis.Dot(normal) <= -(1 - 1e-9) &&
            Math.Abs(outwardFace.Origin.OffsetFrom(plane.Origin).Dot(normal)) <= tolerance;
    }

    /// <summary>Hatches all projected polygonal cut faces of a single body in paper millimetres.</summary>
    /// <param name="faces">Projected material faces with holes, using the same sheet coordinates.</param>
    /// <param name="thinWidth">The thin line width in millimetres, 0.25 by default.</param>
    /// <param name="turned">Uses 135° for the alternate stroke direction instead of 45°.</param>
    /// <param name="colour">The assigned hatch colour index. Indices 0, 1 and 2 select spacing factors 1, 0.6 and 1.6.</param>
    /// <returns>Solid fill when every face is narrower than the spacing, otherwise all clipped strokes in face order.</returns>
    /// <remarks>A full cut uses the paper origin. A half cut shares one phase across all loops to clear vertices.</remarks>
    public (bool Filled, ImmutableArray<HatchMark> Strokes) Hatch(ReadOnlySpan<PolygonHatchRegion> faces,
        double thinWidth = .25, bool turned = false, int colour = 0)
    {
        var spacing = 10 * thinWidth * (colour switch { 1 => .6, 2 => 1.6, _ => 1 });
        if (!(spacing > 0 && double.IsFinite(spacing)))
            throw new ArgumentOutOfRangeException(nameof(thinWidth));
        if (faces.IsEmpty)
            return (false, []);
        var fill = true;
        foreach (var face in faces)
        {
            ArgumentNullException.ThrowIfNull(face);
            _ = new HatchClipper(face, new HatchLimits());
            if (fill && 2 * Clearance(face) >= spacing)
                fill = false;
        }
        if (fill)
            return (true, []);

        var angle = turned ? 3 * (Math.PI / 4) : Math.PI / 4;
        var origin = IsHalf ? Anchor(faces, angle, spacing) : default;
        HatchLineFamily family = new(angle, origin, 0, spacing);
        var strokes = ImmutableArray.CreateBuilder<HatchMark>();
        foreach (var face in faces)
            strokes.AddRange(PlanarHatching.Generate(face, [family]));
        return (false, strokes.ToImmutable());
    }

    private static bool InRange(Point2d point) => Math.Abs(point.X) <= Limit && Math.Abs(point.Y) <= Limit;

    private static double Modulo(double value, double period)
    {
        var remainder = value % period;
        return remainder < 0 ? remainder + period : remainder;
    }

    // section_reach::hatch_origin breaks ties at the last gap, including the one across zero.
    private static Point2d Anchor(ReadOnlySpan<PolygonHatchRegion> faces, double angle, double spacing)
    {
        var (sin, cos) = Math.SinCos(angle);
        var normal = new Vector2d(-sin, cos);
        var heights = new List<double>();
        foreach (var face in faces)
        {
            Include(face.Outer);
            if (!face.Holes.IsDefault)
                foreach (var hole in face.Holes)
                    Include(hole);
        }
        heights.Sort();
        var phase = 0d;
        var widest = 0d;
        for (var i = 0; i < heights.Count; i++)
        {
            var next = i + 1 == heights.Count ? heights[0] + spacing : heights[i + 1];
            var gap = next - heights[i];
            if (gap >= widest)
            {
                widest = gap;
                phase = Modulo((heights[i] + next) * .5, spacing);
            }
        }
        return new(normal.X * phase, normal.Y * phase);

        void Include(ImmutableArray<Point2d> loop)
        {
            foreach (var point in loop)
            {
                var value = Modulo(normal.X * point.X + normal.Y * point.Y, spacing);
                if (double.IsFinite(value))
                    heights.Add(value);
            }
        }
    }

    // profile.rs::max_clearance searches the polygon and its holes on a 32 by 32
    // grid, then follows the best of eight neighbours, halving on a plateau.
    private static double Clearance(PolygonHatchRegion face)
    {
        const int divisions = 32;
        var sides = new List<PlanarSegment2d>();
        Include(face.Outer);
        if (!face.Holes.IsDefault)
            foreach (var hole in face.Holes)
                Include(hole);

        var bounds = new Bounds2d(sides[0].Start);
        foreach (var side in sides)
            bounds = bounds.Include(side.Start);
        var best = 0d;
        var at = bounds.Midpoint;
        for (var i = 0; i <= divisions; i++)
        for (var j = 0; j <= divisions; j++)
            TryPoint(new(bounds.Min.X + bounds.Width * i / divisions, bounds.Min.Y + bounds.Height * j / divisions));

        var step = bounds.MaximumLength / divisions;
        ReadOnlySpan<Vector2d> directions = [new(1, 0), new(-1, 0), new(0, 1), new(0, -1),
            new(1, 1), new(1, -1), new(-1, 1), new(-1, -1)];
        for (var i = 0; i < 60 && step >= bounds.MaximumLength * 1e-9; i++)
        {
            var centre = at;
            var previous = best;
            foreach (var direction in directions)
                TryPoint(centre.Along(direction, step), preferLast: true);
            if (best == previous)
            {
                at = centre;
                step *= .5;
            }
        }
        return best;

        void Include(ImmutableArray<Point2d> loop)
        {
            for (var i = 0; i < loop.Length; i++)
                if (loop[i] != loop[(i + 1) % loop.Length])
                    sides.Add(new(loop[i], loop[(i + 1) % loop.Length]));
        }

        void TryPoint(Point2d p, bool preferLast = false)
        {
            var inside = false;
            var distance = double.PositiveInfinity;
            foreach (var (a, b) in sides)
            {
                if ((a.Y > p.Y) != (b.Y > p.Y) && p.X < a.X + (p.Y - a.Y) / (b.Y - a.Y) * (b.X - a.X))
                    inside = !inside;
                var edge = b.OffsetFrom(a);
                var t = Math.Clamp(p.OffsetFrom(a).Dot(edge) / edge.LengthSquared, 0, 1);
                var gap = p.OffsetFrom(a.Along(edge, t));
                distance = Math.Min(distance, double.Hypot(gap.X, gap.Y));
            }
            if (inside && (distance > best || preferLast && distance == best))
                (best, at) = (distance, p);
        }
    }
}
