using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private sealed class EditBranches
    {
        public List<DistanceBranch> Distances { get; } = [];
        public List<LineSideBranch> LineSides { get; } = [];
        public List<AlongLineBranch> AlongLines { get; } = [];
        public List<RadiusOrderBranch> RadiusOrders { get; } = [];
        public List<TriangleBranch> Triangles { get; } = [];
    }

    private readonly record struct DistanceBranch(SketchConstraintRef2d Address, int First, int Second, int Axis);
    private readonly record struct LineSideBranch(SketchConstraintRef2d Address, int Point, SketchSegment2d Line, double Sign);
    private readonly record struct AlongLineBranch(SketchConstraintRef2d Address, int First, int Second,
        SketchSegment2d Line, double Sign);
    private readonly record struct RadiusOrderBranch(SketchConstraintRef2d Address, SketchCurveRef2d First,
        SketchCurveRef2d Second, double Sign);
    private readonly record struct TriangleBranch(int First, int Second, int Third, double Sign, SketchConstraintRef2d[] Addresses);

    private static EditBranches CaptureEditBranches(SketchSolveRequest2d geometry, SketchSolveResult2d before,
        CancellationToken cancellationToken)
    {
        var result = new EditBranches();
        var x = new CoordinateGroups(before.Points.Length);
        var y = new CoordinateGroups(before.Points.Length);
        var coincident = new CoordinateGroups(before.Points.Length);
        foreach (var point in geometry.PointConstraints)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if ((uint)point.First >= (uint)before.Points.Length || (uint)point.Second >= (uint)before.Points.Length)
                continue;

            switch (point.Kind)
            {
                case PointConstraintKind.Coincident:
                    coincident.Join(point.First, point.Second);
                    x.Join(point.First, point.Second);
                    y.Join(point.First, point.Second);
                    break;
                case PointConstraintKind.Horizontal:
                    y.Join(point.First, point.Second);
                    break;
                case PointConstraintKind.Vertical:
                    x.Join(point.First, point.Second);
                    break;
            }
        }

        foreach (var constraint in geometry.SegmentConstraints)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (constraint.Kind is not (SegmentConstraintKind.Horizontal or SegmentConstraintKind.Vertical) ||
                (uint)constraint.Segment >= (uint)before.Segments.Length)
                continue;

            var line = before.Segments[constraint.Segment];
            var axis = constraint.Kind == SegmentConstraintKind.Horizontal ? y : x;
            axis.Join(line.Start, line.End);
        }

        var neighbors = new Dictionary<int, List<SketchConstraintRef2d>>?[before.Points.Length];
        List<int>?[]? lineMembership = null;
        for (var index = 0; index < geometry.PointConstraints.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var point = geometry.PointConstraints[index];
            if (point.Kind is not (PointConstraintKind.Distance or PointConstraintKind.DistanceX or PointConstraintKind.DistanceY) ||
                (uint)point.First >= (uint)before.Points.Length || (uint)point.Second >= (uint)before.Points.Length)
                continue;

            var address = new SketchConstraintRef2d(SketchConstraintFamily2d.Point, index);
            var axis = point.Kind switch
            {
                PointConstraintKind.DistanceX => 0,
                PointConstraintKind.DistanceY => 1,
                _ => AlignedAxis(point.First, point.Second),
            };
            result.Distances.Add(new(address, point.First, point.Second, axis));
            if (point.Kind == PointConstraintKind.Distance)
            {
                if (point.Value > ResidualTolerance)
                    AddTriangleEdge(point.First, point.Second, address);

                if (!geometry.Segments.IsEmpty)
                {
                    lineMembership ??= IndexLineMembership(geometry, before.Points.Length, coincident, cancellationToken);
                    CaptureAlongLine(before, coincident, lineMembership, point, address, result.AlongLines);
                }
            }
        }

        for (var index = 0; index < geometry.SegmentConstraints.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var constraint = geometry.SegmentConstraints[index];
            if (constraint.Kind != SegmentConstraintKind.Length || (uint)constraint.Segment >= (uint)before.Segments.Length)
                continue;

            var line = before.Segments[constraint.Segment];
            var address = new SketchConstraintRef2d(SketchConstraintFamily2d.Segment, index);
            result.Distances.Add(new(address, line.Start, line.End, AlignedAxis(line.Start, line.End)));
            if (constraint.Value > ResidualTolerance)
                AddTriangleEdge(line.Start, line.End, address);
        }

        for (var index = 0; index < geometry.PointCurveConstraints.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var constraint = geometry.PointCurveConstraints[index];
            if ((constraint.Kind is PointCurveConstraintKind.LineDistance or PointCurveConstraintKind.LinearDiameter) &&
                constraint.Curve.Kind == SketchCurveKind2d.Segment && ContainsCurve(geometry, constraint.Curve) &&
                (uint)constraint.Point < (uint)before.Points.Length)
            {
                var gap = constraint.Kind == PointCurveConstraintKind.LinearDiameter ? constraint.Value / 2 : constraint.Value;
                AddLineSide(new(SketchConstraintFamily2d.PointCurve, index), constraint.Point, constraint.Curve.Index, gap);
            }
        }

        for (var index = 0; index < geometry.CurvePairConstraints.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var constraint = geometry.CurvePairConstraints[index];
            if (!ContainsCurve(geometry, constraint.First) || !ContainsCurve(geometry, constraint.Second))
                continue;
            if (IsFreeform(constraint.First) || IsFreeform(constraint.Second))
                continue;

            var address = new SketchConstraintRef2d(SketchConstraintFamily2d.CurvePair, index);
            var firstLine = constraint.First.Kind == SketchCurveKind2d.Segment;
            var secondLine = constraint.Second.Kind == SketchCurveKind2d.Segment;
            if (constraint.Kind is CurvePairConstraintKind.LineRoundDistance or CurvePairConstraintKind.Tangent &&
                firstLine != secondLine)
            {
                var (line, round) = constraint.First.Kind == SketchCurveKind2d.Segment
                    ? (constraint.First, constraint.Second) : (constraint.Second, constraint.First);
                var center = round.Kind == SketchCurveKind2d.Circle ? before.Circles[round.Index].Center : before.Arcs[round.Index].Center;
                var radius = RoundRadius(before, round);
                AddLineSide(address, center, line.Index, constraint.Kind == CurvePairConstraintKind.Tangent
                    ? radius : radius + constraint.Value);
            }
            else if (constraint.Kind == CurvePairConstraintKind.RoundDistance && constraint.GapKind == RoundGapKind.Nested &&
                !firstLine && !secondLine)
            {
                var difference = RoundRadius(before, constraint.First) - RoundRadius(before, constraint.Second);
                if (Math.Abs(difference) > ResidualTolerance)
                    result.RadiusOrders.Add(new(address, constraint.First, constraint.Second, Math.Sign(difference)));
            }
        }

        CaptureTriangleBranches(before, neighbors, result.Triangles, cancellationToken);
        return result;

        int AlignedAxis(int first, int second)
        {
            var sameX = x.GetCoordinate(first).Root == x.GetCoordinate(second).Root;
            var sameY = y.GetCoordinate(first).Root == y.GetCoordinate(second).Root;
            return sameX == sameY ? -1 : sameX ? 1 : 0;
        }

        void AddTriangleEdge(int first, int second, SketchConstraintRef2d address)
        {
            first = coincident.GetCoordinate(first).Root;
            second = coincident.GetCoordinate(second).Root;
            if (first == second)
                return;
            if (first > second)
                (first, second) = (second, first);

            var outgoing = neighbors[first] ??= [];
            if (!outgoing.TryGetValue(second, out var owners))
                outgoing.Add(second, owners = []);
            owners.Add(address);
        }

        void AddLineSide(SketchConstraintRef2d address, int point, int segment, double size)
        {
            var line = before.Segments[segment];
            var start = before.Points[line.Start].Position;
            var direction = before.Points[line.End].Position.OffsetFrom(start);
            if (direction.TryUnitize(out var unit))
            {
                var gap = unit.Cross(before.Points[point].Position.OffsetFrom(start));
                if (Math.Abs(gap) > Math.Max(ResidualTolerance, 1e-3 * size))
                    result.LineSides.Add(new(address, point, line, Math.Sign(gap)));
            }
        }
    }

    private static List<int>?[] IndexLineMembership(SketchSolveRequest2d geometry, int pointCount,
        CoordinateGroups coincident, CancellationToken cancellationToken)
    {
        var lines = new List<int>?[pointCount];
        for (var index = 0; index < geometry.Segments.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var segment = geometry.Segments[index];
            Include(segment.Start, index);
            Include(segment.End, index);
        }

        foreach (var constraint in geometry.PointCurveConstraints)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (constraint.Curve.Kind == SketchCurveKind2d.Segment && ContainsCurve(geometry, constraint.Curve) &&
                constraint.Kind is PointCurveConstraintKind.OnCurve or PointCurveConstraintKind.Midpoint or PointCurveConstraintKind.PointAlong)
                Include(constraint.Point, constraint.Curve.Index);
        }

        return lines;

        void Include(int point, int segment)
        {
            if ((uint)point < (uint)pointCount)
                (lines[coincident.GetCoordinate(point).Root] ??= []).Add(segment);
        }
    }

    private static void CaptureAlongLine(SketchSolveResult2d before, CoordinateGroups coincident, List<int>?[] membership,
        PointConstraint2d distance, SketchConstraintRef2d address, List<AlongLineBranch> branches)
    {
        var first = before.Points[distance.First].Position;
        var second = before.Points[distance.Second].Position;
        var firstLines = membership[coincident.GetCoordinate(distance.First).Root];
        var secondLines = membership[coincident.GetCoordinate(distance.Second).Root];
        if (TryCapture(firstLines, second) || TryCapture(secondLines, first))
            return;

        bool TryCapture(List<int>? lines, Point2d other)
        {
            if (lines is null)
                return false;

            foreach (var index in lines)
            {
                var line = before.Segments[index];
                if ((line.Start == distance.First && line.End == distance.Second) ||
                    (line.End == distance.First && line.Start == distance.Second))
                    continue;

                var start = before.Points[line.Start].Position;
                var end = before.Points[line.End].Position;
                if (!end.OffsetFrom(start).TryUnitize(out var unit) || !IsOnSupportingLine(unit, start, end, other))
                    continue;

                var offset = unit.Dot(second.OffsetFrom(first));
                var tolerance = Math.Max(ResidualTolerance, 1e-3 * distance.Value);
                if (Math.Abs(offset) <= tolerance && distance.Value <= ResidualTolerance &&
                    before.DistanceDirections?.TryGetValue(address, out var previousDirection) == true)
                {
                    // The distance has become exact coincidence. Recover the last usable direction.
                    offset = unit.Dot(previousDirection);
                }

                if (Math.Abs(offset) <= tolerance)
                    continue;

                branches.Add(new(address, distance.First, distance.Second, line, Math.Sign(offset)));
                return true;
            }

            return false;
        }
    }

    private static bool IsOnSupportingLine(Vector2d unit, Point2d start, Point2d end, Point2d point)
    {
        var size = Math.Max(Magnitude(start), Math.Max(Magnitude(end), Magnitude(point)));
        return Math.Abs(unit.Cross(point.OffsetFrom(start))) <= 1e-7 * Math.Max(1, size);

        static double Magnitude(Point2d position) => Math.Max(Math.Abs(position.X), Math.Abs(position.Y));
    }

    private static void CaptureTriangleBranches(SketchSolveResult2d before, Dictionary<int, List<SketchConstraintRef2d>>?[] neighbors,
        List<TriangleBranch> triangles, CancellationToken cancellationToken)
    {
        const int MaximumTriangles = 1024;
        const int MaximumNeighborVisits = 100_000;
        var visits = 0;
        for (var first = 0; first < neighbors.Length; first++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (neighbors[first] is not { } firstNeighbors)
                continue;

            foreach (var (second, firstEdge) in firstNeighbors)
            {
                if (neighbors[second] is not { } secondNeighbors)
                    continue;

                foreach (var (third, secondEdge) in secondNeighbors)
                {
                    if (++visits > MaximumNeighborVisits || triangles.Count == MaximumTriangles)
                        return;
                    if (!firstNeighbors.TryGetValue(third, out var thirdEdge))
                        continue;

                    var turn = TriangleTurn(before.Points[first].Position, before.Points[second].Position,
                        before.Points[third].Position, out var size);
                    if (Math.Abs(turn) > Math.Max(ResidualTolerance, 1e-3 * size))
                        triangles.Add(new(first, second, third, Math.Sign(turn), [.. firstEdge, .. secondEdge, .. thirdEdge]));
                }
            }
        }
    }

    private static ImmutableDictionary<SketchConstraintRef2d, Vector2d> CaptureDistanceDirections(List<DistanceBranch> distances,
        SketchSolveResult2d pose, ImmutableDictionary<SketchConstraintRef2d, Vector2d>? previous)
    {
        var directions = ImmutableDictionary.CreateBuilder<SketchConstraintRef2d, Vector2d>();
        foreach (var distance in distances)
        {
            var offset = pose.Points[distance.Second].Position.OffsetFrom(pose.Points[distance.First].Position);
            var projected = distance.Axis switch
            {
                0 => new Vector2d(offset.X, 0),
                1 => new Vector2d(0, offset.Y),
                _ => offset,
            };
            if (projected.Length > ResidualTolerance && projected.TryUnitize(out var direction))
                directions[distance.Address] = direction;
            else if (previous is not null && previous.TryGetValue(distance.Address, out direction))
                directions[distance.Address] = direction;
        }

        return directions.ToImmutable();
    }

    private static ImmutableArray<SketchConstraintRef2d> FindFoldedBranches(EditBranches branches,
        ImmutableDictionary<SketchConstraintRef2d, Vector2d> directions, SketchSolveResult2d candidate) =>
        EnumerateFoldedBranches(branches, directions, index => candidate.Points[index].Position, curve => RoundRadius(candidate, curve))
            .Distinct().OrderBy(address => address.Family).ThenBy(address => address.Index).ToImmutableArray();

    private static EditBranches SelectMovingBranches(EditBranches branches, Func<int, bool> movesPoint,
        Func<SketchCurveRef2d, bool> movesRadius)
    {
        var selected = new EditBranches();
        selected.Distances.AddRange(branches.Distances.Where(branch => branch.Axis >= 0 &&
            (movesPoint(branch.First) || movesPoint(branch.Second))));
        selected.LineSides.AddRange(branches.LineSides.Where(branch => movesPoint(branch.Point) || MovesLine(branch.Line)));
        selected.AlongLines.AddRange(branches.AlongLines.Where(branch =>
            movesPoint(branch.First) || movesPoint(branch.Second) || MovesLine(branch.Line)));
        selected.RadiusOrders.AddRange(branches.RadiusOrders.Where(branch => movesRadius(branch.First) || movesRadius(branch.Second)));
        selected.Triangles.AddRange(branches.Triangles.Where(branch =>
            movesPoint(branch.First) || movesPoint(branch.Second) || movesPoint(branch.Third)));
        return selected;

        bool MovesLine(SketchSegment2d line) => movesPoint(line.Start) || movesPoint(line.End);
    }

    private static IEnumerable<SketchConstraintRef2d> EnumerateFoldedBranches(EditBranches branches,
        IReadOnlyDictionary<SketchConstraintRef2d, Vector2d> directions, Func<int, Point2d> pointAt,
        Func<SketchCurveRef2d, double> radiusAt, bool requireLineDirection = false)
    {
        foreach (var distance in branches.Distances)
        {
            if (distance.Axis < 0 || !directions.TryGetValue(distance.Address, out var direction))
                continue;

            var offset = pointAt(distance.Second).OffsetFrom(pointAt(distance.First));
            if (offset[distance.Axis] * direction[distance.Axis] < -ResidualTolerance)
                yield return distance.Address;
        }

        foreach (var side in branches.LineSides)
        {
            var start = pointAt(side.Line.Start);
            var along = pointAt(side.Line.End).OffsetFrom(start);
            if (along.TryUnitize(out var unit)
                ? unit.Cross(pointAt(side.Point).OffsetFrom(start)) * side.Sign < -ResidualTolerance : requireLineDirection)
                yield return side.Address;
        }

        foreach (var branch in branches.AlongLines)
        {
            var along = pointAt(branch.Line.End).OffsetFrom(pointAt(branch.Line.Start));
            if (along.TryUnitize(out var unit)
                ? unit.Dot(pointAt(branch.Second).OffsetFrom(pointAt(branch.First))) * branch.Sign < -ResidualTolerance
                : requireLineDirection)
                yield return branch.Address;
        }

        foreach (var order in branches.RadiusOrders)
            if ((radiusAt(order.First) - radiusAt(order.Second)) * order.Sign < -ResidualTolerance)
                yield return order.Address;

        foreach (var triangle in branches.Triangles)
            if (TriangleTurn(pointAt(triangle.First), pointAt(triangle.Second), pointAt(triangle.Third), out _) *
                triangle.Sign < -ResidualTolerance)
                foreach (var address in triangle.Addresses)
                    yield return address;
    }

    private static double RoundRadius(SketchSolveResult2d pose, SketchCurveRef2d curve) =>
        curve.Kind == SketchCurveKind2d.Circle ? pose.Circles[curve.Index].Radius : pose.GetArcDimensions(curve.Index).Radius;

    private static double TriangleTurn(Point2d a, Point2d b, Point2d c, out double size)
    {
        var edge = b.OffsetFrom(a);
        var other = c.OffsetFrom(a);
        size = Math.Max(edge.Length, Math.Max(other.Length, c.DistanceTo(b)));
        return edge.TryUnitize(out var direction) ? direction.Cross(other) : 0;
    }
}
