// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts joins and closed-chain checks from SolidCraft's crates/sketch/src/offset.rs.

namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private readonly record struct OffsetSpan(Point2d Start, Point2d End, Point2d Center = default,
        double Radius = 0, bool Forward = true)
    {
        public Vector2d Direction => End.OffsetFrom(Start);

        public Vector2d Along(Point2d at)
        {
            if (Radius == 0)
                return Direction;
            var radial = at.OffsetFrom(Center);
            return SketchAngles2d.Perpendicular(Forward ? radial : -radial);
        }

        public bool ContainsInterior(Point2d point, double tolerance)
        {
            if (Radius == 0)
            {
                var line = new Line2d(Start, Direction);
                var (parameter, _, distance) = line.ClosestPointTo(point);
                var margin = tolerance / Direction.Length;
                return distance <= tolerance && parameter > margin && parameter < 1 - margin;
            }

            var radial = point.OffsetFrom(Center);
            var from = (Forward ? Start : End).OffsetFrom(Center);
            var to = (Forward ? End : Start).OffsetFrom(Center);
            var angle = SketchArc2d.CounterclockwiseSweep(from, radial);
            var sweep = SketchArc2d.CounterclockwiseSweep(from, to);
            var marginRadians = tolerance / Radius;
            return Math.Abs(radial.Length - Radius) <= tolerance && angle > marginRadians && angle < sweep - marginRadians;
        }

        public (double MinX, double MinY, double MaxX, double MaxY) Bounds => Radius == 0
            ? (Math.Min(Start.X, End.X), Math.Min(Start.Y, End.Y), Math.Max(Start.X, End.X), Math.Max(Start.Y, End.Y))
            : (Center.X - Radius, Center.Y - Radius, Center.X + Radius, Center.Y + Radius);
    }

    private sealed partial class OffsetGeometry
    {
        private static SketchCurveRef2d? RefreshChain(OffsetWork work, SketchPoint2d[] points,
            ReadOnlySpan<SketchSegment2d> segments, ReadOnlySpan<SketchCircle2d> circles,
            ReadOnlySpan<SketchArc2d> arcs, CancellationToken cancellationToken)
        {
            const double JointTolerance = 1e-6;
            var count = work.Pieces.Length;
            var original = new OffsetSpan[count];
            var support = new OffsetSpan[count];
            for (var index = 0; index < count; index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var offset = work.Pieces[index].Value;
                if (!TryBuildSpan(points, offset, Bind(segments, circles, arcs, offset.Source), out original[index], out support[index]))
                    return offset.Output;
            }

            var joined = (OffsetSpan[])support.Clone();
            var rounds = work.Rounds.ToDictionary(round => round.After);
            Span<Point2d> crossings = stackalloc Point2d[2];
            for (var index = 0; index < (work.Closed ? count : count - 1); index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var next = (index + 1) % count;
                if (HasRevivedLine(original[index].End, original[next].Start, work.Pieces[index].Value.Distance,
                        support[index], support[next], points, segments, cancellationToken))
                    return work.Pieces[index].Value.Output;
                if (rounds.TryGetValue(index, out var boundRound))
                {
                    if (original[index].End.DistanceTo(original[next].Start) > JointTolerance)
                        return boundRound.Curve;
                    continue;
                }

                var before = support[index];
                var after = support[next];
                var joint = before.End;
                if (joint.DistanceTo(after.Start) >= JointTolerance)
                {
                    var roots = FindOffsetCrossings(before, after, crossings);
                    if (roots == 0)
                        return work.Pieces[index].Value.Output;
                    joint = roots == 1 ? crossings[0] : SelectCrossing(before, after, crossings[0], crossings[1]);
                }
                joined[index] = joined[index] with { End = joint };
                joined[next] = joined[next] with { Start = joint };
            }

            var positions = new Dictionary<int, Point2d>();
            var boundary = new List<OffsetSpan>(count + rounds.Count);
            for (var index = 0; index < count; index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var value = work.Pieces[index].Value;
                var trimmed = joined[index];
                var binding = Bind(segments, circles, arcs, value.Output);
                var opposite = trimmed.Radius != 0 && !value.Forward;
                if ((trimmed.Radius == 0 && trimmed.Direction.Dot(support[index].Direction) <= ResidualTolerance) ||
                    !Propose(binding.Start, opposite ? trimmed.End : trimmed.Start) || !Propose(binding.End, opposite ? trimmed.Start : trimmed.End))
                    return value.Output;
                boundary.Add(trimmed);

                if (!rounds.TryGetValue(index, out var round))
                    continue;
                var roundBinding = Bind(segments, circles, arcs, round.Curve);
                var nextStart = joined[(index + 1) % count].Start;
                var ccw = value.Distance < 0;
                if (!Propose(roundBinding.Start, ccw ? trimmed.End : nextStart) || !Propose(roundBinding.End, ccw ? nextStart : trimmed.End))
                    return round.Curve;
                boundary.Add(new(trimmed.End, nextStart, points[roundBinding.Center].Position, Math.Abs(value.Distance), ccw));
            }

            if (work.Closed && !CrossesItself(original, true, cancellationToken) && CrossesItself(boundary.ToArray(), false, cancellationToken))
                return work.Pieces[0].Value.Output;

            foreach (var (point, position) in positions)
                points[point] = points[point] with { Position = position };
            return null;

            bool Propose(int point, Point2d position)
            {
                if (!IsCoordinateValid(position.X) || !IsCoordinateValid(position.Y))
                    return false;
                return positions.TryAdd(point, position) || positions[point].DistanceTo(position) <= ResidualTolerance;
            }

        }

        private static Point2d SelectCrossing(OffsetSpan before, OffsetSpan after, Point2d first, Point2d second)
        {
            var guess = new Line2d(before.End, after.Start.OffsetFrom(before.End)).Evaluate(0.5);
            var near = first.DistanceTo(guess);
            var far = second.DistanceTo(guess);
            if (far < near)
            {
                (first, second) = (second, first);
                (near, far) = (far, near);
            }

            return far - near <= ResidualTolerance * (1 + first.DistanceTo(second)) && !CutsBothShort(first) && CutsBothShort(second)
                ? second : first;

            bool CutsBothShort(Point2d point) => point.OffsetFrom(before.End).Dot(before.Along(before.End)) < 0 &&
                point.OffsetFrom(after.Start).Dot(after.Along(after.Start)) > 0;
        }

        public static int FindOffsetCrossings(OffsetSpan first, OffsetSpan second, Span<Point2d> crossings)
        {
            if (first.Radius == 0 && second.Radius == 0)
            {
                if (!first.Direction.TryUnitize(out var u) || !second.Direction.TryUnitize(out var v) || Math.Abs(u.Cross(v)) < 1e-12)
                    return 0;
                var delta = second.Start.OffsetFrom(first.Start);
                var scale = Math.Max(1, Math.Max(Math.Abs(delta.X), Math.Abs(delta.Y)));
                // Solve near the origin, with speeds that keep Core's absolute determinant tolerance
                // below the unit-vector angular cutoff checked above.
                var left = new Line2d(default, u * 2);
                var right = new Line2d(new(delta.X / scale, delta.Y / scale), v * 2);
                if (!left.TryIntersect(right, out var parameters))
                    return 0;
                crossings[0] = new Line2d(first.Start, u).Evaluate(parameters.FirstParameter * (2 * scale));
                return 1;
            }

            if (first.Radius == 0 || second.Radius == 0)
            {
                var line = first.Radius == 0 ? first : second;
                var arc = first.Radius == 0 ? second : first;
                var relative = line.Start.OffsetFrom(arc.Center);
                var direction = line.Direction;
                var line3d = new Line3d(new(relative.X, relative.Y, 0), new(direction.X, direction.Y, 0));
                Span<double> parameters = stackalloc double[2];
                if (!Circle3d.TryCreate(default, arc.Radius, out var circle) ||
                    !circle.TryIntersectProjectedLine(line3d, parameters, out var hits))
                    return 0;
                var planar = new Line2d(line.Start, direction);
                for (var index = 0; index < hits; index++)
                    crossings[index] = planar.Evaluate(parameters[index]);
                return hits;
            }

            var centers = second.Center.OffsetFrom(first.Center);
            Span<Point3d> points = stackalloc Point3d[2];
            if (centers.Length < 1e-12 || !Circle3d.TryCreate(default, first.Radius, out var c1) ||
                !Circle3d.TryCreate(new(centers.X, centers.Y, 0), second.Radius, out var c2) ||
                !c1.TryIntersectProjectedCircle(c2, points, out var count, out var coincident) || coincident)
                return 0;

            for (var index = 0; index < count; index++)
            {
                // Native circle pairs enumerate the left crossing first in the center-line frame.
                var point = points[count - index - 1];
                crossings[index] = new(first.Center.X + point.X, first.Center.Y + point.Y);
            }
            return count;
        }

        private static bool CrossesItself(OffsetSpan[] pieces, bool touching, CancellationToken cancellationToken)
        {
            if (pieces.Length is < 2 or > 1000)
                return false;
            var xMin = double.MaxValue;
            var xMax = double.MinValue;
            var yMin = double.MaxValue;
            var yMax = double.MinValue;
            foreach (var piece in pieces)
            {
                xMin = Math.Min(xMin, Math.Min(piece.Start.X, piece.End.X));
                xMax = Math.Max(xMax, Math.Max(piece.Start.X, piece.End.X));
                yMin = Math.Min(yMin, Math.Min(piece.Start.Y, piece.End.Y));
                yMax = Math.Max(yMax, Math.Max(piece.Start.Y, piece.End.Y));
            }

            var extent = Math.Max(ResidualTolerance, Math.Max(xMax - xMin, yMax - yMin));
            var reach = Math.Max(Math.Max(Math.Abs(xMin), Math.Abs(xMax)), Math.Max(Math.Abs(yMin), Math.Abs(yMax)));
            var tolerance = ResidualTolerance * extent + 1e-12 * reach;
            var near = 1e-6 * extent + 1e-12 * reach;
            Span<Point2d> crossings = stackalloc Point2d[2];
            for (var i = 0; i < pieces.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var first = pieces[i];
                var a = first.Bounds;
                for (var j = i + 1; j < pieces.Length; j++)
                {
                    var second = pieces[j];
                    var b = second.Bounds;
                    if (a.MaxX < b.MinX - tolerance || b.MaxX < a.MinX - tolerance || a.MaxY < b.MinY - tolerance || b.MaxY < a.MinY - tolerance)
                        continue;

                    var includeEnds = touching && j != i + 1 && (i != 0 || j != pieces.Length - 1);
                    var sharedStart = AtEnd(second, first.Start, tolerance);
                    var sharedEnd = AtEnd(second, first.End, tolerance);
                    if (includeEnds && (sharedStart || sharedEnd))
                        return true;

                    var hits = FindOffsetCrossings(first, second, crossings);
                    for (var k = 0; k < hits; k++)
                    {
                        var point = crossings[k];
                        if ((includeEnds || ((!sharedStart || point.DistanceTo(first.Start) > near) && (!sharedEnd || point.DistanceTo(first.End) > near))) &&
                            On(first, point) && On(second, point))
                            return true;
                    }

                    if (first.Radius == 0 && second.Radius == 0 && first.Direction.TryUnitize(out var u))
                    {
                        var start = second.Start.OffsetFrom(first.Start);
                        var end = second.End.OffsetFrom(first.Start);
                        var s = start.Dot(u);
                        var t = end.Dot(u);
                        if (Math.Abs(start.Cross(u)) <= tolerance && Math.Abs(end.Cross(u)) <= tolerance &&
                            Math.Min(Math.Max(s, t), first.Direction.Length) - Math.Max(Math.Min(s, t), 0) > near)
                            return true;
                    }

                    bool On(OffsetSpan piece, Point2d point) => piece.ContainsInterior(point, tolerance) ||
                        (includeEnds && AtEnd(piece, point, tolerance));
                }
            }

            return false;

            static bool AtEnd(OffsetSpan piece, Point2d point, double tolerance) =>
                point.DistanceTo(piece.Start) <= tolerance || point.DistanceTo(piece.End) <= tolerance;
        }
    }
}
