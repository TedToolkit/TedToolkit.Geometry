namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private static SketchPoint2d[]? SeedTargetAnchors(SketchSolveRequest2d geometry, SketchSolveResult2d before,
        ReadOnlySpan<SketchPointTarget2d> targets, CancellationToken cancellationToken)
    {
        const int MaximumLoci = 16;
        var authored = before.Points;
        var placed = new Point2d?[authored.Length];
        var fixedPoints = ReadFixedPoints(before);
        var movedAnchor = false;
        foreach (var target in targets)
        {
            var point = authored[target.Point];
            var moved = point.Position.DistanceTo(target.Position) > ResidualTolerance;
            if (fixedPoints[target.Point] && moved)
                return null;
            movedAnchor |= moved;
            placed[target.Point] = target.Position;
        }
        if (!movedAnchor)
            return null;
        for (var index = 0; index < placed.Length; index++)
            if (fixedPoints[index])
                placed[index] = authored[index].Position;

        var fixedRadii = new bool[geometry.Circles.Length];
        for (var index = 0; index < fixedRadii.Length; index++)
            fixedRadii[index] = geometry.Circles[index].IsFixed;
        foreach (var radius in geometry.CircleConstraints)
            if ((uint)radius.First < (uint)fixedRadii.Length && radius.Kind is CircleConstraintKind.Radius or CircleConstraintKind.Diameter)
                fixedRadii[radius.First] = true;

        var rules = new List<TargetAnchorLocus>?[authored.Length];
        var dependents = new List<int>?[authored.Length];
        var count = 0;
        foreach (var constraint in geometry.PointConstraints)
            AddPointRelation(constraint);
        foreach (var constraint in geometry.SegmentConstraints)
        {
            if ((uint)constraint.Segment >= (uint)geometry.Segments.Length)
                continue;
            var segment = geometry.Segments[constraint.Segment];
            var kind = constraint.Kind switch
            {
                SegmentConstraintKind.Length => PointConstraintKind.Distance,
                SegmentConstraintKind.Horizontal => PointConstraintKind.Horizontal,
                SegmentConstraintKind.Vertical => PointConstraintKind.Vertical,
                _ => (PointConstraintKind?)null,
            };
            if (kind is { } relation)
                AddPointRelation(new(relation, segment.Start, segment.End) { Value = constraint.Value });
        }

        foreach (var constraint in geometry.PointCurveConstraints)
        {
            if (constraint.Kind is PointCurveConstraintKind.OnCurve or PointCurveConstraintKind.RoundDistance)
            {
                var gap = constraint.Kind == PointCurveConstraintKind.OnCurve ? 0 : constraint.Inside ? -constraint.Value : constraint.Value;
                if (constraint.Curve.Kind == SketchCurveKind2d.Circle && (uint)constraint.Curve.Index < (uint)fixedRadii.Length &&
                    fixedRadii[constraint.Curve.Index])
                {
                    var circle = geometry.Circles[constraint.Curve.Index];
                    Add(constraint.Point, new(circle.Center, -1, TargetLocusKind.Circle, circle.Radius + gap));
                }
                else if (constraint.Curve.Kind == SketchCurveKind2d.Arc && (uint)constraint.Curve.Index < (uint)geometry.Arcs.Length)
                {
                    var arc = geometry.Arcs[constraint.Curve.Index];
                    Add(constraint.Point, new(arc.Center, arc.Start, TargetLocusKind.Arc, gap));
                }
            }

            if (constraint.Curve.Kind != SketchCurveKind2d.Segment || (uint)constraint.Curve.Index >= (uint)geometry.Segments.Length)
                continue;
            var line = geometry.Segments[constraint.Curve.Index];
            switch (constraint.Kind)
            {
                case PointCurveConstraintKind.OnCurve:
                case PointCurveConstraintKind.LineDistance:
                case PointCurveConstraintKind.LinearDiameter:
                    var offset = constraint.Kind switch
                    {
                        PointCurveConstraintKind.OnCurve => 0,
                        PointCurveConstraintKind.LinearDiameter => constraint.Value / 2,
                        _ => constraint.Value,
                    };
                    Add(constraint.Point, new(line.Start, line.End, TargetLocusKind.Line, offset));
                    break;
                case PointCurveConstraintKind.Midpoint:
                case PointCurveConstraintKind.PointAlong:
                    var fraction = constraint.Kind == PointCurveConstraintKind.Midpoint ? .5 : constraint.Value;
                    Add(constraint.Point, new(line.Start, line.End, TargetLocusKind.Along, fraction));
                    break;
            }
        }

        if (count == 0)
            return null;

        var queue = new Queue<int>();
        var queued = new bool[authored.Length];
        for (var index = 0; index < placed.Length; index++)
            if (placed[index].HasValue)
                Wake(index);

        SketchPoint2d[]? seeded = null;
        var loci = new List<ReferenceSeedLocus>(MaximumLoci);
        var candidates = new List<Vector2d>(2);
        var work = 32L * (authored.Length + (long)count);
        while (work > 0 && queue.TryDequeue(out var point))
        {
            cancellationToken.ThrowIfCancellationRequested();
            queued[point] = false;
            if (placed[point].HasValue || rules[point] is not { } ties)
                continue;
            var origin = authored[point].Position;
            loci.Clear();
            var readsNewPose = false;
            foreach (var tie in ties)
            {
                if (--work <= 0)
                    return seeded;
                if (placed[tie.First] is not { } first)
                    continue;
                var next = tie.Second >= 0 ? placed[tie.Second] : default(Point2d);
                if (next is not { } second)
                    continue;
                if (TryBuildTargetLocus(tie, authored[tie.First].Position.OffsetFrom(origin),
                    tie.Second >= 0 ? authored[tie.Second].Position.OffsetFrom(origin) : default,
                    first.OffsetFrom(origin), second.OffsetFrom(origin)) is not { } locus)
                    continue;
                loci.Add(locus);
                readsNewPose |= first.DistanceTo(authored[tie.First].Position) > ResidualTolerance ||
                    (tie.Second >= 0 && second.DistanceTo(authored[tie.Second].Position) > ResidualTolerance);
                if (loci.Count > MaximumLoci)
                    break;
            }
            work -= loci.Count * loci.Count;
            if (loci.Count > MaximumLoci || !TrySelectTargetPlacement(loci, candidates, out var offset))
                continue;

            var position = readsNewPose ? new Point2d(origin.X + offset.X, origin.Y + offset.Y) : origin;
            if (!IsCoordinateValid(position.X) || !IsCoordinateValid(position.Y))
                continue;
            placed[point] = position;
            if (readsNewPose && offset.Length > ResidualTolerance)
            {
                seeded ??= authored.ToArray();
                seeded[point] = authored[point] with { Position = position };
            }
            Wake(point);
        }
        return seeded;

        void AddPointRelation(PointConstraint2d relation)
        {
            var kind = relation.Kind switch
            {
                PointConstraintKind.Coincident or PointConstraintKind.Distance => TargetLocusKind.Circle,
                PointConstraintKind.Vertical or PointConstraintKind.DistanceX => TargetLocusKind.Vertical,
                PointConstraintKind.Horizontal or PointConstraintKind.DistanceY => TargetLocusKind.Horizontal,
                _ => (TargetLocusKind?)null,
            };
            if (kind is not { } locus)
                return;
            var value = relation.Kind is PointConstraintKind.Coincident or PointConstraintKind.Vertical or PointConstraintKind.Horizontal
                ? 0 : relation.Value;
            Add(relation.First, new(relation.Second, -1, locus, value));
            Add(relation.Second, new(relation.First, -1, locus, value));
        }

        void Add(int point, TargetAnchorLocus link)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if ((uint)point >= (uint)authored.Length || (uint)link.First >= (uint)authored.Length ||
                link.Second >= authored.Length || placed[point].HasValue ||
                point == link.First || point == link.Second || !double.IsFinite(link.Value))
                return;
            (rules[point] ??= []).Add(link);
            (dependents[link.First] ??= []).Add(point);
            if (link.Second >= 0)
                (dependents[link.Second] ??= []).Add(point);
            count++;
        }

        void Wake(int point)
        {
            if (dependents[point] is not { } waiting)
                return;
            foreach (var dependent in waiting)
                if (!placed[dependent].HasValue && !queued[dependent])
                {
                    queued[dependent] = true;
                    queue.Enqueue(dependent);
                }
        }
    }

    private static ReferenceSeedLocus? TryBuildTargetLocus(TargetAnchorLocus link, Vector2d priorFirst, Vector2d priorSecond,
        Vector2d first, Vector2d second)
    {
        if (link.Kind == TargetLocusKind.Along)
            return new(new(first + (second - first) * link.Value, default, 0),
                new RoundSeedLocus(priorFirst + (priorSecond - priorFirst) * link.Value, default, 0));
        if (link.Kind is TargetLocusKind.Circle or TargetLocusKind.Arc)
        {
            var radius = link.Kind == TargetLocusKind.Arc ? (second - first).Length + link.Value : link.Value;
            var before = link.Kind == TargetLocusKind.Arc ? (priorSecond - priorFirst).Length + link.Value : link.Value;
            if (radius < 0 || before < 0 || radius > 2 * Math.Sqrt(2) * MaximumCoordinate)
                return null;
            return new(new(first, default, radius), new RoundSeedLocus(priorFirst, default, before));
        }

        var axis = link.Kind == TargetLocusKind.Vertical ? new Vector2d(0, -1) : new(1, 0);
        var priorAxis = axis;
        if (link.Kind == TargetLocusKind.Line &&
            (!(second - first).TryUnitize(out axis) || !(priorSecond - priorFirst).TryUnitize(out priorAxis)))
            return null;
        var side = priorFirst.Cross(priorAxis);
        if (link.Value < 0 || (link.Value > ResidualTolerance && Math.Abs(side) <= ResidualTolerance))
            return null;
        var shift = side < 0 ? -link.Value : link.Value;
        return new(new(first + SketchEllipseGeometry.Perpendicular(axis) * shift, axis, 0),
            new RoundSeedLocus(priorFirst + SketchEllipseGeometry.Perpendicular(priorAxis) * shift, priorAxis, 0));
    }

    private static bool TrySelectTargetPlacement(List<ReferenceSeedLocus> loci, List<Vector2d> candidates, out Vector2d offset)
    {
        offset = default;
        if (loci.Count == 0)
            return false;
        var tolerance = ResidualTolerance * Math.Max(1, loci.Max(locus => locus.Current.Radius));

        foreach (var locus in loci)
            if (!locus.Current.IsLine && locus.Current.Radius == 0)
            {
                offset = locus.Current.Origin;
                return Fits(offset);
            }

        for (var first = 0; first < loci.Count - 1; first++)
            for (var second = first + 1; second < loci.Count; second++)
            {
                var a = loci[first];
                var b = loci[second];
                candidates.Clear();
                AddRoundSeedIntersections(a.Current, b.Current, candidates);
                if (candidates.Count == 1 && a.Current.IsLine && b.Current.IsLine && Fits(candidates[0]))
                {
                    offset = candidates[0];
                    return true;
                }
                // Only transverse intersections anchor other placements.
                if (candidates.Count != 2 || (candidates[0] - candidates[1]).Length <= 1e-6 *
                    Math.Max(1, Math.Max(a.Current.Radius, b.Current.Radius)))
                    continue;
                var firstFits = Fits(candidates[0]);
                var secondFits = Fits(candidates[1]);
                if (firstFits != secondFits)
                {
                    offset = firstFits ? candidates[0] : candidates[1];
                    return true;
                }
                if (firstFits && SelectMirrorCandidate(a, b, default, candidates, tolerance) is { } authored)
                {
                    offset = authored;
                    return true;
                }
            }
        return false;

        bool Fits(Vector2d candidate) => loci.TrueForAll(locus => locus.Current.Contains(candidate, tolerance));
    }

    private static Vector2d? SelectMirrorCandidate(ReferenceSeedLocus a, ReferenceSeedLocus b, Vector2d reference,
        List<Vector2d> candidates, double tolerance)
    {
        if (a.Reference is not { } first || b.Reference is not { } second || (first.IsLine && second.IsLine))
            return null;
        var side = MirrorSide(first, second, reference);
        if (Math.Abs(side) <= tolerance)
            return null;
        var sign = Math.Sign(side);
        var onFirst = sign * MirrorSide(a.Current, b.Current, candidates[0]) > tolerance;
        var onSecond = sign * MirrorSide(a.Current, b.Current, candidates[1]) > tolerance;
        return onFirst == onSecond ? null : onFirst ? candidates[0] : candidates[1];

        static double MirrorSide(RoundSeedLocus first, RoundSeedLocus second, Vector2d point)
        {
            if (first.IsLine)
                (first, second) = (second, first);
            if (second.IsLine)
                return second.Direction.Dot(point - first.Origin);
            return (second.Origin - first.Origin).TryUnitize(out var axis) ? axis.Cross(point - first.Origin) : 0;
        }
    }

    private enum TargetLocusKind { Circle, Arc, Vertical, Horizontal, Line, Along }
    private readonly record struct TargetAnchorLocus(int First, int Second, TargetLocusKind Kind, double Value);
    private readonly record struct ReferenceSeedLocus(RoundSeedLocus Current, RoundSeedLocus? Reference);
}
