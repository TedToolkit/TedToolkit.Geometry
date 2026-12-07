// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts analytic face boundary classification from SolidCraft's crates/sketch/src/link_loops.rs.

namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private const double FaceBoundaryTolerance = 1e-7;
    private const int MaximumFaceBoundarySize = 512;

    private sealed record LinkFaceBoundary(List<int> Curves, Bounds2d Bounds, (int Lines, int Arcs, int Circles) ShapeCounts)
    {
        public int Depth { get; set; }
    }

    private readonly record struct LinkFaceSide(int StartIndex, int EndIndex, Point2d Start, Point2d End,
        Point2d Center, double Radius, double StartAngle, double Sweep)
    {
        public bool IsRound => Radius > 0;
        public bool IsCircle => StartIndex < 0;
        public Vector2d Direction => End.OffsetFrom(Start);

        public Point2d At(double fraction)
        {
            if (!IsRound)
                return new Line2d(Start, Direction).Evaluate(fraction);
            if (fraction == 0)
                return Start;
            if (fraction == 1)
                return End;
            return AtAngle(StartAngle + Sweep * fraction);
        }

        public Bounds2d Bounds()
        {
            var bounds = new Bounds2d(Start, End);
            if (IsRound)
            {
                foreach (var angle in (ReadOnlySpan<double>)[0, Math.PI / 2, Math.PI, Math.PI * 1.5])
                    if (IncludesAngle(angle, FaceBoundaryTolerance))
                        bounds = bounds.Union(new(AtAngle(angle)));
            }
            return bounds;
        }

        private Point2d AtAngle(double angle)
        {
            var (sin, cos) = Math.SinCos(angle);
            return new(Center.X + Radius * cos, Center.Y + Radius * sin);
        }

        private bool IncludesAngle(double angle, double tolerance)
        {
            var offset = SketchAngles2d.Positive(angle - StartAngle);
            var allowance = tolerance / Radius;
            return IsCircle || offset <= Sweep + allowance || offset >= Math.Tau - allowance;
        }

        public bool Includes(Point2d point, double tolerance)
        {
            if (!IsRound)
            {
                var (parameter, _, distance) = new Line2d(Start, Direction).ClosestPointTo(point);
                var allowance = tolerance / Direction.Length;
                return distance <= tolerance && parameter >= -allowance && parameter <= 1 + allowance;
            }
            var delta = point.OffsetFrom(Center);
            return Math.Abs(delta.Length - Radius) <= tolerance && IncludesAngle(Math.Atan2(delta.Y, delta.X), tolerance);
        }

        public int? RayCrossings(Point2d point, double tolerance)
        {
            if (!IsCircle && (Math.Abs(Start.Y - point.Y) <= tolerance || Math.Abs(End.Y - point.Y) <= tolerance))
                return null;
            if (!IsRound)
            {
                if ((Start.Y > point.Y) == (End.Y > point.Y))
                    return 0;
                var dx = (Start.X - point.X) + (point.Y - Start.Y) * Direction.X / Direction.Y;
                return Math.Abs(dx) <= tolerance ? null : dx > 0 ? 1 : 0;
            }

            var y = (point.Y - Center.Y) / Radius;
            if (Math.Abs(Math.Abs(y) - 1) <= tolerance / Radius)
                return null;
            if (Math.Abs(y) >= 1)
                return 0;
            var angle = Math.Asin(y);
            var crossings = 0;
            foreach (var theta in (ReadOnlySpan<double>)[angle, Math.PI - angle])
            {
                if (!IncludesAngle(theta, 0))
                    continue;
                var dx = (Center.X - point.X) + Radius * Math.Cos(theta);
                if (Math.Abs(dx) <= tolerance)
                    return null;
                if (dx > 0)
                    crossings++;
            }
            return crossings;
        }
    }

    private static bool IsAnalyticFaceCandidate(LinkCurve[] curves, SketchPoint2d[] points, int[] owned)
    {
        if (curves.Length is 0 or > MaximumFaceBoundarySize || owned.Length > MaximumFaceBoundarySize ||
            curves.Any(curve => curve.Address.Kind is not (SketchCurveKind2d.Segment or SketchCurveKind2d.Arc or SketchCurveKind2d.Circle)))
            return false;
        if (curves.SelectMany(curve => curve.Points).Distinct().Count() != owned.Length)
            return false;
        if (curves.Any(curve => curve.Address.Kind != SketchCurveKind2d.Segment))
            return true;
        var start = points[owned[0]].Position;
        var farthest = points[owned.MaxBy(index => start.DistanceTo(points[index].Position))].Position;
        var direction = farthest.OffsetFrom(start);
        var width = direction.Length;
        return direction.TryUnitize(out var axis) &&
            owned.Any(index => Math.Abs(points[index].Position.OffsetFrom(start).Cross(axis)) > Math.Max(FaceBoundaryTolerance, width * 1e-9));
    }

    private static void PreserveSharedFaceCorners(SketchPoint2d[] oldPoints, SketchPoint2d[] freshPoints, int[] owned,
        LinkCurve[] freshCurves, int[] pointMatches)
    {
        // Downstream topology relies on the saved coordinates at a shared corner.
        // Preserve the vertices through movements smaller than the merge tolerance.
        if (!freshCurves.SelectMany(curve => curve.Start >= 0 ? new[] { curve.Start, curve.End } : [])
            .CountBy(point => point).Any(count => count.Value > 2) ||
            !owned.All(point => oldPoints[point].Position.DistanceTo(freshPoints[pointMatches[point]].Position) <= FaceBoundaryTolerance))
            return;

        foreach (var point in owned)
        {
            var current = pointMatches[point];
            freshPoints[current] = freshPoints[current] with { Position = oldPoints[point].Position };
        }
    }

    private static List<LinkFaceBoundary>? ReadFaceBoundaries(LinkCurve[] curves, SketchPoint2d[] points, int[] owned,
        CancellationToken cancellationToken)
    {
        var sides = new LinkFaceSide[curves.Length];
        var bounds = new Bounds2d[curves.Length];
        var incidence = new Dictionary<int, List<int>>();
        for (var index = 0; index < curves.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var curve = curves[index];
            if (curve.Address.Kind == SketchCurveKind2d.Segment)
            {
                var a = points[curve.Start].Position;
                var b = points[curve.End].Position;
                if (a.DistanceTo(b) <= ResidualTolerance)
                    return null;
                sides[index] = new(curve.Start, curve.End, a, b, default, 0, 0, 0);
            }
            else
            {
                var center = points[curve.Center].Position;
                if (!(curve.Radius > ResidualTolerance && double.IsFinite(curve.Radius)))
                    return null;
                if (curve.Address.Kind == SketchCurveKind2d.Circle)
                {
                    var seam = new Point2d(center.X + curve.Radius, center.Y);
                    sides[index] = new(-1, -1, seam, seam, center, curve.Radius, 0, Math.Tau);
                }
                else
                {
                    var startIndex = curve.Points[1];
                    var endIndex = curve.Points[2];
                    var start = points[startIndex].Position;
                    var end = points[endIndex].Position;
                    var radial = start.OffsetFrom(center);
                    var endRadial = end.OffsetFrom(center);
                    var sweep = SketchArc2d.CounterclockwiseSweep(radial, endRadial);
                    if (startIndex == endIndex || sweep <= ResidualTolerance ||
                        Math.Abs(radial.Length - endRadial.Length) > FaceBoundaryTolerance)
                        return null;
                    sides[index] = new(startIndex, endIndex, start, end, center, radial.Length, Math.Atan2(radial.Y, radial.X), sweep);
                }
            }
            var side = sides[index];
            bounds[index] = side.Bounds();
            if (!side.IsCircle)
            {
                AddIncident(side.StartIndex, index);
                AddIncident(side.EndIndex, index);
            }
        }

        if (owned.Any(index => !IsCoordinateValid(points[index].Position.X) || !IsCoordinateValid(points[index].Position.Y)) ||
            incidence.Values.Any(edges => edges.Count is not (2 or 4)))
            return null;

        var loopOfSide = SketchConstraintAddressMap2d.InitializeMap(sides.Length, 0);
        var boundaries = new List<LinkFaceBoundary>();
        for (var first = 0; first < sides.Length; first++)
        {
            if (loopOfSide[first] >= 0)
                continue;
            var members = new List<int>();
            var extent = Bounds2d.Empty;
            (int Lines, int Arcs, int Circles) counts = default;
            var pending = new Stack<int>();
            pending.Push(first);
            while (pending.TryPop(out var index))
            {
                if (loopOfSide[index] >= 0)
                    continue;
                loopOfSide[index] = boundaries.Count;
                members.Add(index);
                extent = extent.Union(bounds[index]);
                var side = sides[index];
                if (side.IsCircle)
                {
                    counts.Circles++;
                    continue;
                }
                if (side.IsRound)
                    counts.Arcs++;
                else
                    counts.Lines++;
                foreach (var incident in incidence[side.StartIndex])
                    pending.Push(incident);
                foreach (var incident in incidence[side.EndIndex])
                    pending.Push(incident);
            }
            boundaries.Add(new(members, extent, counts));
        }

        var tolerance = Math.Max(FaceBoundaryTolerance, boundaries.Max(boundary => boundary.Bounds.Size.Length) * 1e-10);
        for (var first = 0; first < sides.Length; first++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            for (var second = first + 1; second < sides.Length; second++)
                if (!bounds[first].IsDisjointFrom(bounds[second], tolerance) &&
                    !FaceSidesClear(sides[first], sides[second], tolerance))
                    return null;
        }

        var work = 262_144;
        foreach (var inner in boundaries)
        {
            cancellationToken.ThrowIfCancellationRequested();
            foreach (var outer in boundaries)
            {
                if (ReferenceEquals(inner, outer) || inner.Bounds.IsDisjointFrom(outer.Bounds, tolerance))
                    continue;
                bool? inside = null;
                foreach (var piece in inner.Curves)
                {
                    foreach (var fraction in (ReadOnlySpan<double>)[.317, .613, .823])
                    {
                        work -= outer.Curves.Count;
                        if (work < 0)
                            return null;
                        inside = ContainsFaceBoundary(outer, sides[piece].At(fraction), sides, tolerance);
                        if (inside.HasValue)
                            break;
                    }
                    if (inside.HasValue)
                        break;
                }
                if (inside is null)
                    return null;
                if (inside.Value)
                    inner.Depth++;
            }
        }
        return boundaries;

        void AddIncident(int point, int curve)
        {
            if (!incidence.TryGetValue(point, out var edges))
                incidence.Add(point, edges = []);
            edges.Add(curve);
        }
    }

    private static bool? ContainsFaceBoundary(LinkFaceBoundary boundary, Point2d point, LinkFaceSide[] sides, double tolerance)
    {
        var crossings = 0;
        foreach (var index in boundary.Curves)
        {
            if (sides[index].RayCrossings(point, tolerance) is not { } count)
                return null;
            crossings += count;
        }
        return (crossings & 1) != 0;
    }

    private static bool FaceSidesClear(LinkFaceSide first, LinkFaceSide second, double tolerance)
    {
        foreach (var fraction in (ReadOnlySpan<double>)[0d, .5, 1d])
        {
            var a = first.At(fraction);
            var b = second.At(fraction);
            if ((second.Includes(a, tolerance) && !AtSharedVertex(a)) || (first.Includes(b, tolerance) && !AtSharedVertex(b)))
                return false;
        }
        Span<Point2d> crossings = stackalloc Point2d[2];
        var count = FaceSideCrossings(first, second, tolerance, crossings);
        foreach (var point in crossings[..count])
            if (first.Includes(point, tolerance) && second.Includes(point, tolerance) && !AtSharedVertex(point))
                return false;
        return true;

        bool AtSharedVertex(Point2d point) =>
            (Shared(first.StartIndex) && NearJoint(first.Start, point)) || (Shared(first.EndIndex) && NearJoint(first.End, point));
        bool Shared(int index) => index >= 0 && (index == second.StartIndex || index == second.EndIndex);
        static bool NearJoint(Point2d joint, Point2d point) => point.DistanceTo(joint) <=
            FaceBoundaryTolerance + (128 * (Math.BitIncrement(1d) - 1)) *
            (1 + Math.Max(point.OffsetFrom(default).Length, joint.OffsetFrom(default).Length));
    }

    private static int FaceSideCrossings(LinkFaceSide first, LinkFaceSide second, double tolerance, Span<Point2d> points)
    {
        if (!first.IsRound && !second.IsRound)
            return OffsetGeometry.FindOffsetCrossings(new(first.Start, first.End), new(second.Start, second.End), points);

        if (!first.IsRound || !second.IsRound)
        {
            var line = first.IsRound ? second : first;
            var round = first.IsRound ? first : second;
            if (!line.Direction.TryUnitize(out var axis))
                return 0;
            // Work in the circle frame so a narrow hole can cross a long straight side.
            var relative = round.Center.OffsetFrom(line.Start);
            var gap = relative.Cross(axis);
            var distance = Math.Abs(gap);
            if (distance > round.Radius + tolerance)
                return 0;
            var half = Math.Sqrt(Math.Max(0, round.Radius - distance) * (round.Radius + distance));
            var foot = new Line2d(round.Center, SketchAngles2d.Perpendicular(axis)).Evaluate(gap);
            points[0] = new Line2d(foot, axis).Evaluate(-half);
            points[1] = new Line2d(foot, axis).Evaluate(half);
            return 2;
        }

        var small = first.Radius <= second.Radius ? first : second;
        var large = first.Radius <= second.Radius ? second : first;
        var delta = large.Center.OffsetFrom(small.Center);
        var separation = delta.Length;
        var radius = small.Radius;
        if (separation <= tolerance || separation - large.Radius > radius + tolerance ||
            separation - large.Radius < -radius - tolerance)
            return 0;
        var direction = delta * (1 / separation);
        // Factor the difference of squares and evaluate from the smaller circle.
        var along = ((separation - large.Radius) * (separation + large.Radius) + radius * radius) / (2 * separation);
        var height = Math.Sqrt(Math.Max(0, radius - along) * Math.Max(0, radius + along));
        var crossing = new Line2d(new Line2d(small.Center, direction).Evaluate(along), SketchAngles2d.Perpendicular(direction));
        points[0] = crossing.Evaluate(-height);
        points[1] = crossing.Evaluate(height);
        return 2;
    }
}
