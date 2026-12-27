// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cad-geom/src/plate_layout.rs::seg_length through seg_distance,
// clip_half_plane and cut_corners, and profile.rs::signed_area.

namespace TedToolkit.Geometry;

/// <summary>A plate corner chamfer measured along the boundary on either side of a convex turn.</summary>
/// <param name="Cutback">The desired perpendicular cutback from the corner.</param>
/// <param name="MaximumAngle">The largest included corner angle to cut, in radians.</param>
/// <param name="Share">The maximum fraction of the run to the next cut available on either side.</param>
public readonly record struct JointPlateCornerCut(double Cutback, double MaximumAngle, double Share);

/// <summary>Computes the joint plate outline and its contacts in plate coordinates.</summary>
public static partial class JointPlateLayout
{
    /// <summary>Model distance used for boundary contacts and short pieces, in millimetres.</summary>
    public const double DistanceEpsilon = 1e-9;

    /// <summary>Minimum absolute cross product distinguishing two nonparallel unit directions.</summary>
    public const double ParallelTolerance = 1e-9;

    /// <summary>Measures a line or circular arc. Other segments use their endpoint chord.</summary>
    public static double SegmentLength(PlanarProfileSegment segment) => segment is ProfileArc arc
        ? Math.Abs(arc.Radius * arc.SweepRadians)
        : segment.Start.DistanceTo(segment.End);

    /// <summary>Returns the unit traversal direction at a fraction of the segment.</summary>
    /// <remarks>Uses the chord for noncircular curves. A point or zero sweep gives a nonfinite direction.</remarks>
    public static Vector2d SegmentTangent(PlanarProfileSegment segment, double t)
    {
        Vector2d tangent;
        if (segment is ProfileArc arc)
        {
            var angle = arc.StartAngleRadians + arc.SweepRadians * t;
            tangent = new Vector2d(-Math.Sin(angle), Math.Cos(angle)) * arc.SweepRadians;
        }
        else
            tangent = segment.End.OffsetFrom(segment.Start);
        return PlateUnit(tangent);
    }

    /// <summary>Returns the distance to a bounded line or arc, using the chord of other curves.</summary>
    public static double SegmentDistance(PlanarProfileSegment segment, Point2d point)
    {
        if (segment is ProfileArc arc)
        {
            var radial = point.OffsetFrom(arc.Center);
            var angle = SweepOffset(Math.Atan2(radial.Y, radial.X), arc);
            return angle <= Math.Abs(arc.SweepRadians)
                ? Math.Abs(radial.Length - arc.Radius)
                : Math.Min(point.DistanceTo(arc.Start), point.DistanceTo(arc.End));
        }

        var start = segment.Start;
        var chord = segment.End.OffsetFrom(start);
        var square = chord.LengthSquared;
        var t = square > 0 ? Math.Clamp(point.OffsetFrom(start).Dot(chord) / square, 0, 1) : 0;
        return point.DistanceTo(start.Along(chord, t));
    }

    internal static PlanarProfileSegment SegmentPiece(PlanarProfileSegment segment, double t0, double t1) =>
        segment switch
        {
            ProfileLine line => new ProfileLine(t0 > 0 ? line.Evaluate(t0) : line.Start,
                t1 < 1 ? line.Evaluate(t1) : line.End),
            ProfileArc arc => new ProfileArc(arc.Center, arc.Radius, arc.StartAngleRadians + arc.SweepRadians * t0,
                arc.SweepRadians * (t1 - t0)),
            _ => segment,
        };

    // The caller supplies a unit normal. Tangencies and hits within the metric
    // endpoint allowance cannot change the side of a usable piece.
    internal static double[] LineCrossings(PlanarProfileSegment segment, Point2d origin, Vector2d normal)
    {
        double Side(Point2d p) => p.OffsetFrom(origin).Dot(normal);

        var length = SegmentLength(segment);
        bool Interior(double t) => t * length > DistanceEpsilon && (1 - t) * length > DistanceEpsilon;

        if (segment is ProfileArc arc)
        {
            var cosine = -Side(arc.Center) / arc.Radius;
            if (!(Math.Abs(cosine) < 1))
                return [];
            var phase = Math.Atan2(normal.Y, normal.X);
            var half = Math.Acos(cosine);
            var a = SweepOffset(phase - half, arc) / Math.Abs(arc.SweepRadians);
            var b = SweepOffset(phase + half, arc) / Math.Abs(arc.SweepRadians);
            if (b < a)
                (a, b) = (b, a);
            if (!Interior(a))
                return Interior(b) ? [b] : [];
            return Interior(b) ? [a, b] : [a];
        }

        var start = Side(segment.Start);
        var end = Side(segment.End);
        if (!(start < -DistanceEpsilon && end > DistanceEpsilon || start > DistanceEpsilon && end < -DistanceEpsilon))
            return [];
        var fraction = start / (start - end);
        return Interior(fraction) ? [fraction] : [];
    }

    internal static (double Start, double End)[] SegmentCuts(PlanarProfileSegment segment, IEnumerable<double> ts)
    {
        var length = SegmentLength(segment);
        var values = ts.ToArray();
        Array.Sort(values);
        var spans = new List<(double Start, double End)>(values.Length + 1);
        var start = 0d;
        for (var i = 0; i <= values.Length; i++)
        {
            var end = i == values.Length ? 1 : values[i];
            if ((end - start) * length > DistanceEpsilon)
                spans.Add((start, end));
            start = end;
        }
        return [.. spans];
    }

    /// <summary>Clips the line and arc boundary to the nonpositive side of the directed plane.</summary>
    /// <param name="boundary">The ordered outline to clip.</param>
    /// <param name="origin">A point on the clipping line.</param>
    /// <param name="normal">A vector pointing into the discarded side. A zero or NaN vector selects neither side.</param>
    /// <returns>The clipped traversal, empty when its area is negligible relative to its perimeter.
    /// Disjoint runs of a concave profile are joined along the clipping line in traversal order.</returns>
    /// <exception cref="ArgumentException">The clipped outline exceeds the profile segment limit.</exception>
    public static PlanarProfileLoop ClipHalfPlane(PlanarProfileLoop boundary, Point2d origin, Vector2d normal)
    {
        var unit = PlateUnit(normal);
        var kept = new List<PlanarProfileSegment>();
        foreach (var segment in boundary.Segments)
        {
            var cuts = LineCrossings(segment, origin, unit);
            var start = 0d;
            for (var i = 0; i <= cuts.Length; i++)
            {
                var end = i == cuts.Length ? 1 : cuts[i];
                // One of the stations can be exactly tangent. f64::max ignores
                // a NaN side, so a zero direction leaves the entire run in place.
                var side = double.NegativeInfinity;
                for (var j = 1; j <= 3; j++)
                {
                    var sample = segment.Evaluate(start + (end - start) * (.25 * j));
                    side = double.MaxNumber(side, sample.OffsetFrom(origin).Dot(unit));
                }
                if (side <= DistanceEpsilon)
                    kept.Add(SegmentPiece(segment, start, end));
                start = end;
            }
        }

        var result = new List<PlanarProfileSegment>(kept.Count);
        for (var i = 0; i < kept.Count; i++)
        {
            var end = kept[i].End;
            var next = kept[(i + 1) % kept.Count].Start;
            result.Add(kept[i]);
            if (end.DistanceTo(next) > DistanceEpsilon)
                result.Add(new ProfileLine(end, next));
        }

        var clipped = new PlanarProfileLoop([.. result]);
        var area = PlateSignedArea(clipped);
        var perimeter = 0d;
        foreach (var segment in clipped.Segments)
            perimeter += SegmentLength(segment);
        return !double.IsFinite(area) || Math.Abs(area) <= DistanceEpsilon * perimeter ? new([]) : clipped;
    }

    // Accumulate about the first endpoint so a translation of the plate cannot
    // swamp the area of a thin retained lobe. Arcs contribute a circular cap.
    internal static double PlateSignedArea(PlanarProfileLoop boundary)
    {
        if (boundary.Segments.IsEmpty)
            return 0;
        var origin = boundary.Segments[0].Start;
        var sum = 0d;
        foreach (var segment in boundary.Segments)
        {
            var chord = .5 * segment.Start.OffsetFrom(origin).Cross(segment.End.OffsetFrom(origin));
            sum += segment switch
            {
                ProfileLine => chord,
                ProfileArc arc => chord + .5 * arc.Radius * arc.Radius * (arc.SweepRadians - Math.Sin(arc.SweepRadians)),
                _ => PlanarProfileArea.Term(segment).Value,
            };
        }
        return sum;
    }

    /// <summary>Replaces convex corners of a counterclockwise plate by chords spanning the cutback.</summary>
    /// <param name="boundary">The ordered outline of lines and circular arcs.</param>
    /// <param name="cut">The desired cutback, included angle limit and permitted share of each run.</param>
    /// <returns>The new outline and whether the length to another cut limited any cutback.</returns>
    /// <remarks>Distances run along the perimeter. A single cut has the whole perimeter available
    /// on both sides. Straight joins and inward turns do not interrupt the available run.</remarks>
    /// <exception cref="ArgumentException">The resulting outline exceeds the profile segment limit.</exception>
    public static (PlanarProfileLoop Boundary, bool Limited) CutCorners(PlanarProfileLoop boundary, JointPlateCornerCut cut)
    {
        var segments = boundary.Segments;
        var lengths = new double[segments.Length];
        var positions = new double[segments.Length];
        var corners = new List<(double Position, double Angle)>();
        var perimeter = 0d;
        for (var i = 0; i < segments.Length; i++)
        {
            var incoming = SegmentTangent(segments[i == 0 ? segments.Length - 1 : i - 1], 1);
            var outgoing = SegmentTangent(segments[i], 0);
            var angle = Math.Acos(Math.Clamp((-incoming).Dot(outgoing), -1, 1));
            if (incoming.Cross(outgoing) > ParallelTolerance && angle <= cut.MaximumAngle)
                corners.Add((perimeter, angle));
            positions[i] = perimeter;
            lengths[i] = SegmentLength(segments[i]);
            perimeter += lengths[i];
        }
        if (corners.Count == 0 || !(perimeter > 0 && double.IsFinite(perimeter)))
            return (boundary, false);

        double Gap(double distance)
        {
            var run = WrapPlateDistance(distance, perimeter);
            return run > 0 ? run : perimeter;
        }

        var limited = false;
        var cuts = new (double From, double To)[corners.Count];
        for (var i = 0; i < cuts.Length; i++)
        {
            var (position, angle) = corners[i];
            var previous = corners[i == 0 ? corners.Count - 1 : i - 1].Position;
            var next = corners[(i + 1) % corners.Count].Position;
            var limit = cut.Share * Math.Min(Gap(position - previous), Gap(next - position));
            var distance = cut.Cutback / Math.Cos(.5 * angle);
            limited |= distance > limit;
            var setback = double.MinNumber(distance, limit);
            cuts[i] = (position - setback, position + setback);
        }

        var output = new List<PlanarProfileSegment>();
        for (var i = 0; i < cuts.Length; i++)
        {
            var (a, b) = cuts[i];
            Add(new ProfileLine(At(a), At(b)));
            var start = WrapPlateDistance(b, perimeter);
            var end = start + WrapPlateDistance(cuts[(i + 1) % cuts.Length].From - b, perimeter);
            AppendRun(0, start, end);
            AppendRun(perimeter, start, end);
        }
        return (new([.. output]), limited);

        Point2d At(double position)
        {
            var distance = WrapPlateDistance(position, perimeter);
            var i = FirstAfter(distance, 0);
            return i == segments.Length ? segments[^1].End :
                segments[i].Evaluate((distance - positions[i]) / lengths[i]);
        }

        void Add(PlanarProfileSegment segment)
        {
            if (output.Count >= PlanarProfileLoop.MaximumSegmentCount)
                throw new ArgumentException("The cut plate exceeds the profile segment limit.", nameof(boundary));
            output.Add(segment);
        }

        void AppendRun(double offset, double start, double end)
        {
            for (var j = FirstAfter(start, offset); j < segments.Length; j++)
            {
                var low = positions[j] + offset;
                if (low >= end)
                    break;
                var from = Math.Max(start, low);
                var to = Math.Min(end, low + lengths[j]);
                if (to - from > DistanceEpsilon)
                    Add(SegmentPiece(segments[j], (from - low) / lengths[j], (to - low) / lengths[j]));
            }
        }

        // A station exactly on a join belongs to the following nonempty
        // segment. Search by end station so skipped corners cost no full scan.
        int FirstAfter(double station, double offset)
        {
            var low = 0;
            var high = segments.Length;
            while (low < high)
            {
                var mid = low + (high - low) / 2;
                if (station < positions[mid] + offset + lengths[mid])
                    high = mid;
                else
                    low = mid + 1;
            }
            return low;
        }
    }

    private static Vector2d PlateUnit(Vector2d direction)
    {
        var length = direction.Length;
        return new(direction.X / length, direction.Y / length);
    }

    private static double SweepOffset(double angle, ProfileArc arc) =>
        WrapPlateDistance((angle - arc.StartAngleRadians) * Math.CopySign(1, arc.SweepRadians), Math.Tau);

    private static double WrapPlateDistance(double distance, double period)
    {
        var remainder = distance % period;
        return remainder < 0 ? remainder + period : remainder;
    }
}
