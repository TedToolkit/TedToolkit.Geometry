namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private readonly record struct LinkSense(SketchSegment2d First, SketchSegment2d Second,
        bool FirstGiven, bool SecondGiven, bool Square);

    private static bool[] GetGivenLinkPoints(SketchSolveRequest2d request, bool[] fixedPoints,
        CancellationToken cancellationToken)
    {
        var groups = new CoordinateGroups(fixedPoints.Length);
        foreach (var constraint in request.PointConstraints)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (constraint.Kind == PointConstraintKind.Coincident && (uint)constraint.First < (uint)fixedPoints.Length &&
                (uint)constraint.Second < (uint)fixedPoints.Length)
                groups.Join(constraint.First, constraint.Second);
        }

        var roots = new bool[fixedPoints.Length];
        var given = new bool[fixedPoints.Length];
        for (var index = 0; index < fixedPoints.Length; index++)
            roots[groups.GetCoordinate(index).Root] |= fixedPoints[index];
        for (var index = 0; index < fixedPoints.Length; index++)
            given[index] = roots[groups.GetCoordinate(index).Root];
        return given;
    }

    private static void CaptureLinkCorners(ReadOnlySpan<PointConstraint2d> constraints, SketchSolveResult2d pose,
        bool[] given, EditBranches branches, CancellationToken cancellationToken)
    {
        var anchors = new List<(int Point, int Index)>?[given.Length];
        for (var index = 0; index < constraints.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var constraint = constraints[index];
            if (constraint.Kind != PointConstraintKind.Distance || constraint.Value <= ResidualTolerance ||
                (uint)constraint.First >= (uint)given.Length || (uint)constraint.Second >= (uint)given.Length ||
                given[constraint.First] == given[constraint.Second])
                continue;

            var (anchor, free) = given[constraint.First] ? (constraint.First, constraint.Second) : (constraint.Second, constraint.First);
            (anchors[free] ??= []).Add((anchor, index));
        }

        var visits = 0;
        for (var corner = 0; corner < anchors.Length; corner++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (anchors[corner] is not { Count: >= 2 } basePoints)
                continue;

            // A pair of given points supplies the base of an intersection of
            // two distance circles, even when the base has no driving length.
            for (var a = 0; a < basePoints.Count - 1; a++)
            for (var b = a + 1; b < basePoints.Count; b++)
            {
                if (++visits > 100_000 || branches.Triangles.Count >= 1024)
                    return;
                var (first, firstConstraint) = basePoints[a];
                var (second, secondConstraint) = basePoints[b];
                var turn = TriangleTurn(pose.Points[first].Position, pose.Points[second].Position,
                    pose.Points[corner].Position, out var size);
                if (Math.Abs(turn) > Math.Max(ResidualTolerance, 1e-3 * size))
                    branches.Triangles.Add(new(first, second, corner, Math.Sign(turn),
                        [new(SketchConstraintFamily2d.Point, firstConstraint), new(SketchConstraintFamily2d.Point, secondConstraint)]));
            }
        }
    }

    private static List<LinkSense> CaptureLinkSenses(ReadOnlySpan<SegmentRelation2d> relations,
        IReadOnlyList<SketchSegment2d> segments, bool[] given)
    {
        var senses = new List<LinkSense>();
        foreach (var relation in relations)
        {
            if (relation.Kind is not (SegmentRelationKind.Parallel or SegmentRelationKind.Perpendicular) ||
                (uint)relation.First >= (uint)segments.Count || (uint)relation.Second >= (uint)segments.Count)
                continue;

            var first = segments[relation.First];
            var second = segments[relation.Second];
            var firstGiven = given[first.Start] && given[first.End];
            var secondGiven = given[second.Start] && given[second.End];
            if (!firstGiven || !secondGiven)
                senses.Add(new(first, second, firstGiven, secondGiven, relation.Kind == SegmentRelationKind.Perpendicular));
        }

        return senses;
    }

    private static bool KeepsLinkSenses(List<LinkSense> senses, SketchSolveResult2d before, SketchSolveResult2d candidate,
        double reach)
    {
        const double EndForEnd = -0.999;
        foreach (var sense in senses)
        {
            if (!TryGetLinkDirection(before, sense.First, reach, out var oldA) ||
                !TryGetLinkDirection(before, sense.Second, reach, out var oldB) ||
                !TryGetLinkDirection(candidate, sense.First, reach, out var newA) ||
                !TryGetLinkDirection(candidate, sense.Second, reach, out var newB))
                continue;

            if ((sense.FirstGiven && oldA.Dot(newA) < EndForEnd) || (sense.SecondGiven && oldB.Dot(newB) < EndForEnd))
                continue;

            var oldSign = sense.Square ? oldA.Cross(oldB) : oldA.Dot(oldB);
            var newSign = sense.Square ? newA.Cross(newB) : newA.Dot(newB);
            if (oldSign * newSign < 0)
                return false;
        }

        return true;
    }

    private static bool TryGetLinkDirection(SketchSolveResult2d pose, SketchSegment2d line, double reach, out Vector2d direction)
    {
        var vector = pose.Points[line.End].Position.OffsetFrom(pose.Points[line.Start].Position);
        return vector.TryUnitize(out direction) && vector.Length > reach;
    }
}
