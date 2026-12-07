// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts place_on, part and crossings in solidcore/src/develop/layout.rs.

namespace TedToolkit.Geometry;

public static partial class SheetLayout
{
    private readonly record struct RipMeeting(int First, double FirstParameter, int Second, double SecondParameter, Point2d Point);

    private static double ClosestRipParameter(PlanarProfileSegment segment, Point2d target)
    {
        if (segment is ProfileLine line)
        {
            var chord = line.End.OffsetFrom(line.Start);
            return chord.LengthSquared > 0 ? Math.Clamp(target.OffsetFrom(line.Start).Dot(chord) / chord.LengthSquared, 0, 1) : 0;
        }
        if (segment is ProfileArc arc)
        {
            var radial = target.OffsetFrom(arc.Center);
            var offset = Math.Atan2(radial.Y, radial.X) - arc.StartAngleRadians;
            var parameter = CellGridPiece.PositiveAngle(arc.SweepRadians > 0 ? offset : -offset) / Math.Abs(arc.SweepRadians);
            if (parameter <= 1)
                return parameter;
            return target.DistanceTo(arc.Start) <= target.DistanceTo(arc.End) ? 0 : 1;
        }
        var hits = RipSpline(segment).SolvePoint(new(target.X, target.Y, 0), new(SingleResult: true));
        return hits.Length == 0 ? 0 : hits[0].Parameters.Min;
    }

    private static double RipEdgeLength(PlanarProfileSegment segment) => segment switch
    {
        ProfileLine line => line.Start.DistanceTo(line.End),
        ProfileArc arc => Math.Abs(arc.Radius * arc.SweepRadians),
        _ => RipSpline(segment).GetArcLength(),
    };

    private static PlanarProfileSegment RipPart(PlanarProfileSegment segment, double low, double high)
    {
        // Match the profile splitter's guard at a segment endpoint.
        const double margin = 1e-9;
        if (low > 0)
            segment = ExtractRipPart(segment, Math.Clamp(low, margin, 1 - margin), 1);
        var fraction = low < 1 ? (high - low) / (1 - low) : 1;
        return fraction >= 1 ? segment : ExtractRipPart(segment, 0, Math.Clamp(fraction, margin, 1 - margin));
    }

    private static PlanarProfileSegment ExtractRipPart(PlanarProfileSegment segment, double low, double high)
    {
        if (segment is ProfileLine)
            return new ProfileLine(segment.Evaluate(low), segment.Evaluate(high));
        if (segment is ProfileArc arc)
            return arc with { StartAngleRadians = arc.StartAngleRadians + low * arc.SweepRadians,
                SweepRadians = (high - low) * arc.SweepRadians };
        var piece = RipSpline(segment).Extract(new(low, high));
        var points = piece.ControlPoints.ToArray().Select(p => new Point2d(p.X, p.Y)).ToArray();
        if (segment is not ProfileConic)
            return new ProfileBezier([.. points]);
        var weights = piece.Weights;
        var middle = weights.IsEmpty ? 1 : weights[1] / Math.Sqrt(weights[0] * weights[2]);
        return new ProfileConic(points[0], points[1], points[2], middle);
    }

    private static bool TryRipEndDirection(PlanarProfileSegment segment, bool atEnd, out Vector2d direction)
    {
        if (segment is ProfileLine line)
            return RigidTransform2d.TryNormalize(line.End.OffsetFrom(line.Start), out direction);
        if (segment is ProfileArc arc)
        {
            var angle = arc.StartAngleRadians + (atEnd ? arc.SweepRadians : 0);
            var (sin, cos) = Math.SinCos(angle);
            direction = new Vector2d(-sin, cos) * Math.CopySign(1, arc.SweepRadians);
            return true;
        }
        var controls = segment.BuildSpans()[0];
        var start = atEnd ? segment.End : segment.Start;
        for (var i = 1; i < controls.Length; i++)
        {
            var control = PlanarProfileSegment.Project(controls[atEnd ? controls.Length - 1 - i : i]);
            var offset = atEnd ? start.OffsetFrom(control) : control.OffsetFrom(start);
            if (RigidTransform2d.TryNormalize(offset, out direction))
                return true;
        }
        direction = new(1, 0);
        return true;
    }

    private static IEnumerable<RipMeeting> RipMeetings(List<RipEdge> first, List<RipEdge> second, CancellationToken cancellationToken)
    {
        for (var i = 0; i < first.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            for (var j = 0; j < second.Count; j++)
                foreach (var hit in RipMeetings(first[i].Segment, second[j].Segment))
                    yield return hit with { First = i, Second = j };
        }
    }

    private static List<RipMeeting> RipMeetings(PlanarProfileSegment first, PlanarProfileSegment second)
    {
        var result = new List<RipMeeting>();
        if (first is ProfileLine a && second is ProfileLine b)
        {
            var u = a.End.OffsetFrom(a.Start);
            var v = b.End.OffsetFrom(b.Start);
            var cross = u.Cross(v);
            var delta = b.Start.OffsetFrom(a.Start);
            if (Math.Abs(cross) > 1e-15 * u.Length * v.Length)
                Append(delta.Cross(v) / cross, delta.Cross(u) / cross);
            return result;
        }

        var firstAnalytic = AsRipPiece(first);
        var secondAnalytic = AsRipPiece(second);
        if (firstAnalytic is { } x && secondAnalytic is { } y)
        {
            Span<Point2d> hits = stackalloc Point2d[4];
            var count = CellGridFreeClip.Intersections(x, y, hits);
            for (var i = 0; i < count; i++)
                Append(ClosestRipParameter(first, hits[i]), ClosestRipParameter(second, hits[i]));
        }
        else if (first is ProfileLine firstLine)
            AppendSplineLine(firstLine, second, swap: false);
        else if (second is ProfileLine secondLine)
            AppendSplineLine(secondLine, first, swap: true);
        else
        {
            var hits = RipSpline(first).IntersectCurve(RipSpline(second), 1e-10);
            foreach (var hit in hits.Points)
            {
                var u = firstAnalytic.HasValue
                    ? ClosestRipParameter(first, new(hit.FirstPoint.X, hit.FirstPoint.Y))
                    : hit.FirstParameter;
                var v = secondAnalytic.HasValue
                    ? ClosestRipParameter(second, new(hit.SecondPoint.X, hit.SecondPoint.Y))
                    : hit.SecondParameter;
                Append(u, v);
            }
        }
        return result;

        void Append(double u, double v)
        {
            if (!(u is >= -RipTolerance and <= 1 + RipTolerance && v is >= -RipTolerance and <= 1 + RipTolerance))
                return;
            u = Math.Clamp(u, 0, 1);
            v = Math.Clamp(v, 0, 1);
            var point = first.Evaluate(u);
            if (point.DistanceTo(second.Evaluate(v)) <= OutlineTolerance)
                result.Add(new(0, u, 0, v, point));
        }

        void AppendSplineLine(ProfileLine line, PlanarProfileSegment other, bool swap)
        {
            var way = line.End.OffsetFrom(line.Start);
            if (!RigidTransform2d.TryNormalize(way, out var unit))
                return;
            var origin = line.Start;
            var plane = new Plane3d(new(origin.X, origin.Y, 0), new(-unit.Y, unit.X, 0));
            foreach (var hit in RipSpline(other).IntersectPlane(plane))
            {
                if (hit.IsRange)
                    continue;
                var along = new Point2d(hit.Point.X, hit.Point.Y).OffsetFrom(origin).Dot(unit) / way.Length;
                if (swap)
                    Append(hit.Parameters.Min, along);
                else
                    Append(along, hit.Parameters.Min);
            }
        }
    }

    private static CellGridPiece? AsRipPiece(PlanarProfileSegment segment) => segment switch
    {
        ProfileLine line => new(line.Start, line.End),
        ProfileArc arc => CellGridPiece.Arc(arc.Center, arc.Radius, arc.StartAngleRadians, arc.SweepRadians),
        _ => null,
    };

    private static BSplineCurve RipSpline(PlanarProfileSegment segment)
    {
        var placed = PlanarProfilePlacement.Lift(segment, Frame3d.Identity);
        return placed.Curve switch
        {
            BSplineCurve spline => spline,
            Circle3d circle => new CircularArc3d(circle, placed.Interval.Min, placed.Interval.Max).ToBSplineCurve(),
            _ => throw new ArgumentException("The rip query requires a curved profile segment.", nameof(segment)),
        };
    }
}
