// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cad-geom/src/plate_layout.rs::strip_distance, strip_lines, strip_point,
// boundary_runs, overhang_pieces, hole_point_valid, hole_runs, strip_contact and packer_pieces.

namespace TedToolkit.Geometry;

/// <summary>A plate member's planar band, through the joint or beginning at one station.</summary>
/// <param name="Direction">The unit run direction pointing away from the joint.</param>
/// <param name="Side">Signed offset of the centre line along the left normal.</param>
/// <param name="Width">Full band width in millimetres.</param>
/// <param name="Start">First station along the direction, or null for a through member.</param>
public readonly record struct JointPlateStrip(Vector2d Direction, double Side, double Width, double? Start);

public static partial class JointPlateLayout
{
    /// <summary>Locates a station along the member with a signed displacement to the left of its centre line.</summary>
    /// <remarks>The caller supplies a unit direction. Stations are measured from the joint, including on a branch.</remarks>
    public static Point2d StripPoint(JointPlateStrip strip, double along, double across)
    {
        var point = strip.Direction * along + LeftOfStrip(strip) * (strip.Side + across);
        return new(point.X, point.Y);
    }

    internal static double StripDistance(Point2d point, JointPlateStrip strip)
    {
        var p = new Vector2d(point.X, point.Y);
        var along = p.Dot(strip.Direction);
        var across = p.Dot(LeftOfStrip(strip)) - strip.Side;
        var endGap = strip.Start is { } t ? double.MaxNumber(t - along, 0) : 0;
        var sideGap = double.MaxNumber(Math.Abs(across) - .5 * strip.Width, 0);
        return double.Hypot(endGap, sideGap);
    }

    // Each normal points out of the band. The order is also the packer clipping order.
    internal static (Point2d Point, Vector2d Normal)[] StripLines(JointPlateStrip strip)
    {
        var n = LeftOfStrip(strip);
        var left = (StripPoint(strip, 0, .5 * strip.Width), n);
        var right = (StripPoint(strip, 0, -.5 * strip.Width), -n);
        if (strip.Start is not { } start)
            return [left, right];
        var origin = strip.Direction * start;
        return [left, right, (new(origin.X, origin.Y), -strip.Direction)];
    }

    private static Vector2d LeftOfStrip(JointPlateStrip strip) => new(-strip.Direction.Y, strip.Direction.X);

    /// <summary>Splits an ordered boundary of lines and arcs at the sides and starts of the member bands.</summary>
    /// <returns>Boundary pieces and the zero-based first member containing each midpoint, or null when unsupported.</returns>
    public static (PlanarProfileSegment Segment, int? Member)[] BoundaryRuns(
        ReadOnlySpan<JointPlateStrip> strips, PlanarProfileLoop boundary)
    {
        ArgumentNullException.ThrowIfNull(boundary);
        var pieces = new List<(PlanarProfileSegment, int?)>();
        var lines = new List<(Point2d, Vector2d)>();
        foreach (var strip in strips)
            lines.AddRange(StripLines(strip));
        var stations = new List<double>();
        foreach (var segment in boundary.Segments)
        {
            stations.Clear();
            foreach (var (point, normal) in lines)
                stations.AddRange(LineCrossings(segment, point, normal));
            foreach (var (a, b) in SegmentCuts(segment, stations))
            {
                var middle = segment.Evaluate(.5 * (a + b));
                int? owner = null;
                for (var i = 0; i < strips.Length; i++)
                    if (StripDistance(middle, strips[i]) <= DistanceEpsilon)
                    {
                        owner = i;
                        break;
                    }
                pieces.Add((SegmentPiece(segment, a, b), owner));
            }
        }
        return [.. pieces];
    }

    /// <summary>Finds the exposed straight sides beneath the plate, in member order and left side first.</summary>
    /// <param name="strips">The member bands. All bands can obstruct a run.</param>
    /// <param name="reaches">One extent per member. Only members with a reach produce runs.</param>
    /// <param name="boundary">The simple line and arc outline of the plate.</param>
    /// <param name="clearance">Required midpoint distance from the plate boundary, strictly exceeded.</param>
    /// <returns>The member index, segment and length of each run in increasing station order per side.</returns>
    public static (int Member, ProfileLine Segment, double Length)[] OverhangPieces(
        ReadOnlySpan<JointPlateStrip> strips, ReadOnlySpan<double> reaches, PlanarProfileLoop boundary, double clearance)
    {
        ArgumentNullException.ThrowIfNull(boundary);
        if (boundary.Segments.IsEmpty)
            return [];
        var result = new List<(int, ProfileLine, double)>();
        var stations = new List<double>();
        for (var member = 0; member < Math.Min(strips.Length, reaches.Length); member++)
        {
            var strip = strips[member];
            var normal = LeftOfStrip(strip);
            var upper = 1.5 * (reaches[member] + strip.Width);
            var lower = strip.Start ?? -upper;
            if (!(upper > lower))
                continue;

            foreach (var sign in new[] { .5, -.5 })
            {
                var offset = StripPoint(strip, 0, sign * strip.Width);
                var line = new ProfileLine(offset.Along(strip.Direction, lower), offset.Along(strip.Direction, upper));
                if (!line.Start.IsFinite || !line.End.IsFinite)
                    continue;
                stations.Clear();
                for (var i = 0; i < strips.Length; i++)
                    if (i != member)
                        foreach (var (point, axis) in StripLines(strips[i]))
                            stations.AddRange(LineCrossings(line, point, axis));
                foreach (var segment in boundary.Segments)
                {
                    foreach (var t in LineCrossings(segment, offset, normal))
                        Include(segment.Evaluate(t));
                    // Strict crossings omit joints exactly on this side line.
                    if (Math.Abs(segment.Start.OffsetFrom(offset).Dot(normal)) <= DistanceEpsilon)
                        Include(segment.Start);
                    if (Math.Abs(segment.End.OffsetFrom(offset).Dot(normal)) <= DistanceEpsilon)
                        Include(segment.End);
                }

                double? start = null;
                var end = 0d;
                foreach (var (a, b) in SegmentCuts(line, stations))
                {
                    var mid = line.Evaluate(.5 * (a + b));
                    if (InsidePlate(boundary, mid) && BeyondEdges(boundary, mid, clearance) &&
                        OutsideOtherStrips(strips, member, mid))
                    {
                        start ??= a;
                        end = b;
                    }
                    else
                        Finish();
                }
                Finish();

                void Include(Point2d point)
                {
                    var t = (new Vector2d(point.X, point.Y).Dot(strip.Direction) - lower) / (upper - lower);
                    if (t > 0 && t < 1)
                        stations.Add(t);
                }

                void Finish()
                {
                    if (start is not { } a)
                        return;
                    var piece = (ProfileLine)SegmentPiece(line, a, end);
                    result.Add((member, piece, SegmentLength(piece)));
                    start = null;
                }
            }
        }
        return [.. result];
    }

    private static bool BeyondEdges(PlanarProfileLoop boundary, Point2d point, double clearance)
    {
        foreach (var segment in boundary.Segments)
            if (!(SegmentDistance(segment, point) > clearance))
                return false;
        return true;
    }

    private static bool OutsideOtherStrips(ReadOnlySpan<JointPlateStrip> strips, int member, Point2d point)
    {
        for (var i = 0; i < strips.Length; i++)
            if (i != member && !(StripDistance(point, strips[i]) > DistanceEpsilon))
                return false;
        return true;
    }

    /// <summary>Tests plate-edge and other-member clearance for a proposed hole centre.</summary>
    /// <remarks>The simple outline consists of lines and arcs. The clearance comparisons allow
    /// <see cref="DistanceEpsilon"/> of slack. Containment uses the plate's sampled outline.</remarks>
    public static bool HolePointValid(Point2d point, PlanarProfileLoop boundary, double edge,
        ReadOnlySpan<JointPlateStrip> others, double clearance)
    {
        ArgumentNullException.ThrowIfNull(boundary);
        foreach (var strip in others)
            if (!(StripDistance(point, strip) >= clearance - DistanceEpsilon))
                return false;
        foreach (var segment in boundary.Segments)
            if (!(SegmentDistance(segment, point) >= edge - DistanceEpsilon))
                return false;
        return InsidePlate(boundary, point);
    }

    /// <summary>Groups consecutive valid hole samples along a member into inclusive station pairs.</summary>
    /// <param name="strip">The member carrying the hole line.</param>
    /// <param name="across">Signed offset to the left of the member centre line.</param>
    /// <param name="lo">First sampled station along the member.</param>
    /// <param name="step">Station spacing.</param>
    /// <param name="samples">Number of samples, including the first. The caller bounds the search.</param>
    /// <param name="boundary">The simple outline of lines and circular arcs.</param>
    /// <param name="edge">Minimum distance to the boundary.</param>
    /// <param name="others">The other member bands to keep clear of.</param>
    /// <param name="clearance">Minimum distance to each other band.</param>
    /// <returns>Start and end stations in sample order. An isolated sample has equal ends.</returns>
    public static (double Start, double End)[] HoleRuns(JointPlateStrip strip, double across, double lo, double step,
        int samples, PlanarProfileLoop boundary, double edge, ReadOnlySpan<JointPlateStrip> others, double clearance)
    {
        ArgumentNullException.ThrowIfNull(boundary);
        ArgumentOutOfRangeException.ThrowIfNegative(samples);
        if (samples == 0 || boundary.Segments.IsEmpty)
            return [];
        var runs = new List<(double, double)>();
        double? start = null;
        var end = 0d;
        for (var i = 0; i < samples; i++)
        {
            var along = lo + i * step;
            if (HolePointValid(StripPoint(strip, along, across), boundary, edge, others, clearance))
            {
                start ??= along;
                end = along;
            }
            else if (start is { } first)
            {
                runs.Add((first, end));
                start = null;
            }
        }
        if (start is { } last)
            runs.Add((last, end));
        return [.. runs];
    }

    // profile.rs::Loop2::contains uses 0.001 mm chords and ring.rs::contains.
    // Stream each segment's points except its end. The next segment contributes
    // its own start, including at joins where the two endpoints round differently.
    private static bool InsidePlate(PlanarProfileLoop boundary, Point2d point)
    {
        if (boundary.Segments.IsEmpty || !point.IsFinite)
            return false;
        var first = boundary.Segments[0].Start;
        var prior = first;
        var inside = false;
        foreach (var segment in boundary.Segments)
        {
            var chords = 1;
            if (segment is ProfileArc arc)
            {
                var error = Math.Max(.001, Math.Abs(arc.Radius) * 1e-6);
                var angle = error < arc.Radius ? 2 * Math.Acos(Math.Clamp(1 - error / arc.Radius, -1, 1)) : Math.Tau / 8;
                var count = Math.Ceiling(Math.Abs(arc.SweepRadians) / angle);
                if (!double.IsFinite(count))
                    return false;
                chords = (int)Math.Clamp(count, 2, 4096);
            }
            for (var i = 0; i < chords; i++)
                Cross(segment.Evaluate(i / (double)chords));
        }
        Cross(first);
        return inside;

        void Cross(Point2d next)
        {
            if ((prior.Y > point.Y) != (next.Y > point.Y) &&
                point.X < prior.X + (point.Y - prior.Y) / (next.Y - prior.Y) * (next.X - prior.X))
                inside = !inside;
            prior = next;
        }
    }

    /// <summary>Clips an ordered counterclockwise plate outline to the strip's sides and optional start.</summary>
    public static PlanarProfileLoop StripContact(PlanarProfileLoop boundary, JointPlateStrip strip)
    {
        ArgumentNullException.ThrowIfNull(boundary);
        foreach (var (point, normal) in StripLines(strip))
            boundary = ClipHalfPlane(boundary, point, normal);
        return boundary;
    }

    /// <summary>Subtracts the footprints of nearer members from the plate contact of one member.</summary>
    /// <remarks>For each member in input order, the remaining pieces are emitted to the left, then right,
    /// then inside the band behind its start when present. A concave clip can join lobes along the cut.
    /// The caller bounds the number of nearer members.</remarks>
    public static PlanarProfileLoop[] PackerPieces(PlanarProfileLoop boundary, JointPlateStrip own,
        ReadOnlySpan<JointPlateStrip> nearer)
    {
        var contact = StripContact(boundary, own);
        if (contact.Segments.IsEmpty)
            return [];
        var pieces = new List<PlanarProfileLoop> { contact };
        foreach (var strip in nearer)
        {
            var lines = StripLines(strip);
            var next = new List<PlanarProfileLoop>();
            var total = 0;
            foreach (var piece in pieces)
            {
                Add(ClipHalfPlane(piece, lines[0].Point, -lines[0].Normal));
                Add(ClipHalfPlane(piece, lines[1].Point, -lines[1].Normal));
                if (strip.Start.HasValue)
                {
                    var band = ClipHalfPlane(piece, lines[0].Point, lines[0].Normal);
                    band = ClipHalfPlane(band, lines[1].Point, lines[1].Normal);
                    Add(ClipHalfPlane(band, lines[2].Point, strip.Direction));
                }
            }
            pieces = next;
            if (pieces.Count == 0)
                break;

            void Add(PlanarProfileLoop clip)
            {
                if (clip.Segments.IsEmpty)
                    return;
                total += clip.Segments.Length;
                if (total > PlanarProfileLoop.MaximumSegmentCount)
                    throw new ArgumentException("The packer pieces exceed the profile segment limit.", nameof(nearer));
                next.Add(clip);
            }
        }
        return [.. pieces];
    }

}
