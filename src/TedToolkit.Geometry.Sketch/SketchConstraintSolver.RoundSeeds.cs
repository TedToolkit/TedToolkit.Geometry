namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private static List<Vector2d> FindRoundCenterCandidates(List<ResidualBlock> blocks, double[] values,
        BoundPoint moving, Point2d origin, double radius, DistanceEquation[] distances, PointCurveEquation[] attachments,
        CurvePairEquation[] pairs, CancellationToken cancellationToken)
    {
        var loci = GetRoundSeedLoci(blocks, values, moving, origin, distances, attachments, pairs,
            point => !point.CanMove, allowUnknownSide: true, cancellationToken);
        var candidates = new List<Vector2d>();
        var primary = new RoundSeedLocus(default, default, radius);
        foreach (var locus in loci)
            AddRoundSeedIntersections(primary, locus.Current, candidates);
        return candidates;
    }

    private static bool PlaceRoundAnchors(ResidualComponent component, double[] values, DistanceEquation[] distances,
        PointCurveEquation[] attachments, CurvePairEquation[] pairs, CancellationToken cancellationToken)
    {
        const int MaximumAnchorScans = 100_000;
        var placed = new HashSet<int>();
        var pointSet = new HashSet<BoundPoint>();
        var points = new List<BoundPoint>();
        var componentColumns = component.Columns.ToHashSet();
        foreach (var block in component.Blocks)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (block.Family == ResidualFamily.Distance && distances[block.FirstRow] is
                { Kind: PointConstraintKind.Distance } distance)
            {
                AddPoint(new(distance.FirstX, distance.FirstY));
                AddPoint(new(distance.SecondX, distance.SecondY));
            }
            else if (block.Family == ResidualFamily.CurvePair)
            {
                var pair = pairs[block.FirstRow];
                if (pair.Constraint.Kind == CurvePairConstraintKind.EqualRadius)
                    continue;
                AddPoint(pair.First.Center);
                if (pair.HasLine)
                {
                    AddPoint(pair.Line.Start);
                    AddPoint(pair.Line.End);
                }
                else
                    AddPoint(pair.Second.Center);
            }
            else if (block.Family == ResidualFamily.PointCurve)
            {
                var attachment = attachments[block.FirstRow];
                AddPoint(attachment.Point);
                if (attachment.Kind is PointCurveEquationKind.CircleGap or PointCurveEquationKind.RoundGap)
                    AddPoint(attachment.Center);
                if (attachment.Kind is PointCurveEquationKind.LineGap or PointCurveEquationKind.LineDistance or
                    PointCurveEquationKind.LinearDiameter)
                {
                    AddPoint(attachment.Span.Start);
                    AddPoint(attachment.Span.End);
                }
            }
        }

        var changed = false;
        var scans = MaximumAnchorScans;
        var advanced = true;
        while (advanced && scans > 0)
        {
            advanced = false;
            foreach (var point in points)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (IsPlaced(point))
                    continue;
                if (component.Blocks.Count > scans)
                    return changed;

                scans -= component.Blocks.Count;
                var origin = point.At(values);
                var loci = GetRoundSeedLoci(component.Blocks, values, point, origin, distances, attachments, pairs,
                    IsPlaced, allowUnknownSide: false, cancellationToken);
                var reference = point.Initial.OffsetFrom(origin);
                if (IsHeld(point.X))
                    loci.Add(new(new(default, new(0, 1), 0), new RoundSeedLocus(reference, new(0, 1), 0)));
                if (IsHeld(point.Y))
                    loci.Add(new(new(default, new(1, 0), 0), new RoundSeedLocus(reference, new(1, 0), 0)));

                if (!TryPlaceRoundSeedPoint(loci, reference, out var offset) ||
                    !IsCoordinateValid(origin.X + offset.X) || !IsCoordinateValid(origin.Y + offset.Y))
                    continue;

                point.Offset(values, new(IsHeld(point.X) ? 0 : offset.X, IsHeld(point.Y) ? 0 : offset.Y));
                placed.Add(point.X.Column);
                placed.Add(point.Y.Column);
                changed |= offset.Length > ResidualTolerance;
                advanced = true;
            }
        }

        return changed;

        void AddPoint(BoundPoint point)
        {
            if (point.CanMove && (point.X.Column < 0 || componentColumns.Contains(point.X.Column)) &&
                (point.Y.Column < 0 || componentColumns.Contains(point.Y.Column)) && pointSet.Add(point))
                points.Add(point);
        }

        bool IsHeld(SolveCoordinate coordinate) => coordinate.Column < 0 || placed.Contains(coordinate.Column);
        bool IsPlaced(BoundPoint point) => IsHeld(point.X) && IsHeld(point.Y);
    }

    private static bool TryPlaceRoundSeedPoint(List<ReferenceSeedLocus> loci, Vector2d reference, out Vector2d offset)
    {
        offset = default;
        if (loci.Count < 2)
            return false;

        var candidates = new List<Vector2d>();
        for (var first = 0; first < loci.Count; first++)
            for (var second = first + 1; second < loci.Count; second++)
                AddRoundSeedIntersections(loci[first].Current, loci[second].Current, candidates);

        var tolerance = ResidualTolerance * Math.Max(1, loci.Max(locus => locus.Current.Radius));
        candidates.RemoveAll(candidate => loci.Any(locus => !locus.Current.Contains(candidate, tolerance)));
        if (candidates.Count == 1)
        {
            offset = candidates[0];
            return true;
        }

        if (candidates.Count != 2)
            return false;

        for (var first = 0; first < loci.Count; first++)
            for (var second = first + 1; second < loci.Count; second++)
            {
                var a = loci[first];
                var b = loci[second];
                if (SelectMirrorCandidate(a, b, reference, candidates, tolerance) is { } authored)
                {
                    offset = authored;
                    return true;
                }
            }

        foreach (var candidate in candidates)
            if ((candidate - reference).Length <= tolerance)
            {
                offset = candidate;
                return true;
            }
        return false;
    }

    private static List<ReferenceSeedLocus> GetRoundSeedLoci(List<ResidualBlock> blocks, double[] values,
        BoundPoint moving, Point2d origin, DistanceEquation[] distances, PointCurveEquation[] attachments,
        CurvePairEquation[] pairs, Func<BoundPoint, bool> isPlaced, bool allowUnknownSide, CancellationToken cancellationToken)
    {
        // SolidCraft's sketch/loci.rs intersects loci from placed anchors before iterating.
        const int MaximumAnchors = 16;
        var loci = new List<ReferenceSeedLocus>();
        foreach (var block in blocks)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (loci.Count >= MaximumAnchors)
                break;

            if (block.Family == ResidualFamily.Distance)
            {
                AddPointDistance(distances[block.FirstRow]);
                continue;
            }

            if (block.Family == ResidualFamily.CurvePair)
            {
                var pair = pairs[block.FirstRow];
                if (pair.HasLine)
                {
                    if (pair.First.Center == moving && pair.GetLineOffset(values) is { } offset)
                        AddLineOffset(pair.Line, offset);
                }
                else if (pair.GetCenterDistance(values) is { } distance)
                {
                    var anchor = pair.First.Center == moving ? pair.Second.Center : pair.First.Center;
                    if ((pair.First.Center == moving || pair.Second.Center == moving) && anchor != moving && isPlaced(anchor))
                        AddCircle(anchor, distance);
                }

                continue;
            }

            if (block.Family != ResidualFamily.PointCurve)
                continue;

            var attachment = attachments[block.FirstRow];
            if (attachment.Kind == PointCurveEquationKind.CircleGap && attachment.Radius.Column < 0 &&
                attachment.Center == moving && attachment.Point != moving && isPlaced(attachment.Point))
                AddCircle(attachment.Point, RoundGapDistance(attachment, attachment.Radius.At(values)));

            if (attachment.Point != moving)
                continue;

            switch (attachment.Kind)
            {
                case PointCurveEquationKind.LineGap:
                case PointCurveEquationKind.LineDistance:
                case PointCurveEquationKind.LinearDiameter:
                    AddLineOffset(attachment.Span, attachment.Kind == PointCurveEquationKind.LinearDiameter
                        ? attachment.Target / 2 : attachment.Target);
                    break;
                case PointCurveEquationKind.CircleGap when isPlaced(attachment.Center) && attachment.Radius.Column < 0:
                    AddCircleGap(attachment, attachment.Radius.At(values));
                    break;
                case PointCurveEquationKind.RoundGap when isPlaced(attachment.Center) && isPlaced(attachment.Span.Start):
                    AddCircleGap(attachment, attachment.Span.Start.At(values).DistanceTo(attachment.Center.At(values)));
                    break;
            }
        }

        return loci;

        void AddPointDistance(DistanceEquation distance)
        {
            var first = new BoundPoint(distance.FirstX, distance.FirstY);
            var second = new BoundPoint(distance.SecondX, distance.SecondY);
            var matches = distance.Kind switch
            {
                PointConstraintKind.DistanceX => first.X == moving.X,
                PointConstraintKind.DistanceY => first.Y == moving.Y,
                _ => first == moving,
            };
            var (target, anchor) = matches ? (first, second) : (second, first);
            if (target == anchor || !isPlaced(anchor))
                return;

            var reference = moving.Initial.OffsetFrom(anchor.Initial);
            switch (distance.Kind)
            {
                case PointConstraintKind.Distance when target == moving:
                    AddCircle(anchor, distance.Value);
                    break;
                case PointConstraintKind.DistanceX when target.X == moving.X:
                    AddLines(anchor, new(0, -1), new(0, -1), distance.Value, reference.X);
                    break;
                case PointConstraintKind.DistanceY when target.Y == moving.Y:
                    AddLines(anchor, new(1, 0), new(1, 0), distance.Value, reference.Y);
                    break;
            }
        }

        static double RoundGapDistance(PointCurveEquation attachment, double supportRadius) =>
            supportRadius + (attachment.Inside ? -attachment.Target : attachment.Target);

        void AddCircleGap(PointCurveEquation attachment, double supportRadius) =>
            AddCircle(attachment.Center, RoundGapDistance(attachment, supportRadius));

        void AddCircle(BoundPoint center, double distance)
        {
            if (distance >= 0 && double.IsFinite(distance))
                loci.Add(new(new(center.At(values).OffsetFrom(origin), default, distance),
                    new RoundSeedLocus(center.Initial.OffsetFrom(origin), default, distance)));
        }

        void AddLineOffset(BoundSegment line, double offset)
        {
            if (!isPlaced(line.Start) || !isPlaced(line.End) || offset < 0)
                return;

            var reference = line.End.Initial.OffsetFrom(line.Start.Initial);
            var side = reference.TryUnitize(out var unit) ? unit.Cross(moving.Initial.OffsetFrom(line.Start.Initial)) : 0;
            AddLines(line.Start, line.Direction(values), unit, offset, side);
        }

        void AddLines(BoundPoint anchor, Vector2d direction, Vector2d previousDirection, double offset, double side)
        {
            if (!direction.TryUnitize(out var unit))
                return;

            var normal = new Vector2d(-unit.Y, unit.X);
            if (offset <= ResidualTolerance || Math.Abs(side) > ResidualTolerance || allowUnknownSide)
                AddLine(side < -ResidualTolerance ? -offset : offset);
            if (allowUnknownSide && offset > ResidualTolerance && Math.Abs(side) <= ResidualTolerance)
                AddLine(-offset);

            void AddLine(double shift)
            {
                var current = new RoundSeedLocus(anchor.At(values).OffsetFrom(origin) + normal * shift, unit, 0);
                var reference = previousDirection == default ? (RoundSeedLocus?)null :
                    new RoundSeedLocus(anchor.Initial.OffsetFrom(origin) + SketchEllipseGeometry.Perpendicular(previousDirection) * shift,
                        previousDirection, 0);
                loci.Add(new(current, reference));
            }
        }
    }

    private static void AddRoundSeedIntersections(RoundSeedLocus first, RoundSeedLocus second, List<Vector2d> candidates)
    {
        if (first.IsLine && second.IsLine)
        {
            var line = first.AsLine2d();
            if (line.TryIntersect(second.AsLine2d(), out var parameters))
                AddCandidate(line.Evaluate(parameters.FirstParameter).OffsetFrom(default));
            return;
        }

        if (first.IsLine)
            (first, second) = (second, first);

        var circle = first.AsCircle();
        if (second.IsLine)
        {
            var line = second.AsLine3d();
            Span<double> parameters = stackalloc double[2];
            if (circle.TryIntersectProjectedLine(line, parameters, out var count, ResidualTolerance))
                foreach (var parameter in parameters[..count])
                {
                    var point = line.Evaluate(parameter);
                    AddCandidate(new(point.X, point.Y));
                }
        }
        else
        {
            Span<Point3d> points = stackalloc Point3d[2];
            if (circle.TryIntersectProjectedCircle(second.AsCircle(), points, out var count, out _, ResidualTolerance))
                foreach (var point in points[..count])
                    AddCandidate(new(point.X, point.Y));
        }

        void AddCandidate(Vector2d point)
        {
            var tolerance = ResidualTolerance * Math.Max(1, Math.Max(first.Radius, second.Radius));
            if (double.IsFinite(point.X) && double.IsFinite(point.Y) &&
                !candidates.Exists(other => (other - point).Length <= tolerance))
                candidates.Add(point);
        }
    }

    private readonly record struct RoundSeedLocus(Vector2d Origin, Vector2d Direction, double Radius)
    {
        public bool IsLine => Direction != default;
        public Line2d AsLine2d() => new(new(Origin.X, Origin.Y), Direction);
        public Line3d AsLine3d() => new(new(Origin.X, Origin.Y, 0), new(Direction.X, Direction.Y, 0));
        public Circle3d AsCircle() => new(Frame3d.Identity.Translate(new(Origin.X, Origin.Y, 0)), Radius);

        public bool Contains(Vector2d point, double tolerance)
        {
            var offset = point - Origin;
            return IsLine ? Math.Abs(Direction.Cross(offset)) <= tolerance :
                Math.Abs(offset.Length - Radius) <= tolerance;
        }
    }
}
