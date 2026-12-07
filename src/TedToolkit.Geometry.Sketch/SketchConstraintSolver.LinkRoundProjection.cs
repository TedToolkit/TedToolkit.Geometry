namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private static bool PreserveProjectedArcs(LinkCurve[] old, SketchPoint2d[] oldPoints, LinkCurve[] fresh,
        SketchSolveRequest2d projection, ReadOnlySpan<SketchLinkedCurveMatch2d> named,
        CancellationToken cancellationToken, out SketchSolveRequest2d expanded, out SketchLinkedCurveMatch2d[] matches)
    {
        expanded = default;
        matches = [];
        var namedCircles = new HashSet<SketchCurveRef2d>();
        foreach (var match in named)
            if (match.Previous.Kind == SketchCurveKind2d.Circle)
                namedCircles.Add(match.Replacement);
        var circles = fresh.Where(curve => curve.Address.Kind == SketchCurveKind2d.Circle && !namedCircles.Contains(curve.Address)).ToArray();
        var groups = old.Where(curve => curve.Address.Kind == SketchCurveKind2d.Arc && curve.Radius > ResidualTolerance)
            .GroupBy(curve => curve.Center);
        var remaining = MaximumLinkComparisons;
        var splits = new Dictionary<SketchCurveRef2d, LinkCurve[]>();
        foreach (var centerGroup in groups)
        {
            if (circles.Length == 0)
                break;
            var arcs = centerGroup.OrderBy(arc => arc.Radius).ToArray();
            for (var start = 0; start < arcs.Length;)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var radius = arcs[start].Radius;
                var tolerance = LinkMatchTolerance * (1 + radius);
                var end = start + 1;
                while (end < arcs.Length && Math.Abs(arcs[end].Radius - radius) <= tolerance)
                    end++;
                var group = arcs[start..end];
                start = end;
                var center = oldPoints[centerGroup.Key].Position;
                if (group.Length < 2 || !CoversCircle(group, oldPoints, center, radius, tolerance))
                    continue;
                if ((remaining -= circles.Length) < 0)
                    return false;
                var best = SelectCircle(circles, projection.Points, splits, center, radius, tolerance,
                    fresh.Length == 1 && group.Length == old.Length);
                if (best is { } target)
                    splits.Add(target, group);
            }
        }
        var recovered = RecoverProjectedArcs(old, oldPoints, fresh, projection, named, splits, cancellationToken);
        if (splits.Count == 0 && recovered.Count == 0)
            return false;

        var builder = new LinkGeometryBuilder();
        var freshPoints = projection.Points.ToArray();
        var pointMap = SketchConstraintAddressMap2d.InitializeMap(freshPoints.Length, 0);
        var definingPoints = fresh.SelectMany(curve => curve.Points).ToHashSet();
        for (var index = 0; index < freshPoints.Length; index++)
            if (!definingPoints.Contains(index))
                CopyPoint(index);

        var copied = new Dictionary<SketchCurveRef2d, SketchCurveRef2d>();
        var namedMatches = new List<SketchLinkedCurveMatch2d>();
        foreach (var curve in fresh)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (recovered.TryGetValue(curve.Address, out var arcFromSpline))
            {
                var arc = arcFromSpline.Previous;
                var centerPoint = builder.Points.Count;
                builder.Points.Add(new(arcFromSpline.Center, true));
                var added = builder.AddArc(new(centerPoint, CopyPoint(arcFromSpline.Start), CopyPoint(arcFromSpline.End),
                    arc.Start != arc.Points[1], IsFixed: true));
                namedMatches.Add(new(arc.Address, added));
                continue;
            }
            if (!splits.TryGetValue(curve.Address, out var group))
            {
                copied.Add(curve.Address, builder.Append(projection, curve.Address, CopyPoint, linked: true));
                continue;
            }

            var points = new Dictionary<int, int>();
            var center = freshPoints[curve.Center].Position;
            var centerIndex = CopyPoint(curve.Center);
            var oldCenter = oldPoints[group[0].Center].Position;
            foreach (var arc in group)
            {
                var start = Place(arc.Points[1]);
                var end = Place(arc.Points[2]);
                var added = builder.AddArc(new(centerIndex, start, end, arc.Start != arc.Points[1], IsFixed: true));
                namedMatches.Add(new(arc.Address, added));
            }

            int Place(int point)
            {
                if (points.TryGetValue(point, out var index))
                    return index;
                var radial = oldPoints[point].Position.OffsetFrom(oldCenter);
                if (!radial.TryUnitize(out var direction))
                    throw new ArithmeticException("The stored projected arc has no radial direction.");
                var position = new Point2d(center.X + direction.X * curve.Radius, center.Y + direction.Y * curve.Radius);
                if (!IsCoordinateValid(position.X) || !IsCoordinateValid(position.Y))
                    throw new ArgumentOutOfRangeException(nameof(projection), "A recovered circular seam lies outside the sketch range.");
                index = builder.Points.Count;
                builder.Points.Add(new(position, true));
                points.Add(point, index);
                return index;
            }
        }
        var usedOld = namedMatches.Select(match => match.Previous).ToHashSet();
        foreach (var match in named)
            if (copied.TryGetValue(match.Replacement, out var current) && !usedOld.Contains(match.Previous))
                namedMatches.Add(match with { Replacement = current });
        expanded = builder.ToRequest();
        matches = namedMatches.ToArray();
        return true;

        int CopyPoint(int point)
        {
            if (pointMap[point] >= 0)
                return pointMap[point];
            pointMap[point] = builder.Points.Count;
            builder.Points.Add(freshPoints[point]);
            return pointMap[point];
        }
    }

    private static Dictionary<SketchCurveRef2d, RecoveredProjectedArc> RecoverProjectedArcs(LinkCurve[] old,
        SketchPoint2d[] oldPoints, LinkCurve[] fresh, SketchSolveRequest2d projection, ReadOnlySpan<SketchLinkedCurveMatch2d> named,
        Dictionary<SketchCurveRef2d, LinkCurve[]> splits, CancellationToken cancellationToken)
    {
        var arcs = old.Where(curve => curve.Address.Kind == SketchCurveKind2d.Arc && curve.Radius > ResidualTolerance).ToArray();
        var recovered = new Dictionary<SketchCurveRef2d, RecoveredProjectedArc>();
        if (arcs.Length == 0)
            return recovered;
        var byName = named.ToArray().ToDictionary(match => match.Replacement, match => match.Previous);
        var used = splits.Values.SelectMany(group => group.Select(arc => arc.Address)).ToHashSet();
        var remaining = MaximumLinkComparisons;
        foreach (var curve in fresh)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (curve.Start < 0 || curve.Address.Kind is not (SketchCurveKind2d.ControlSpline or SketchCurveKind2d.FitSpline))
                continue;
            if ((remaining -= arcs.Length) < 0)
                break;
            var a = projection.Points[curve.Start].Position;
            var b = projection.Points[curve.End].Position;
            List<Point2d>? samples = null;
            RecoveredProjectedArc? best = null;
            var ambiguous = false;
            foreach (var arc in arcs)
            {
                if (used.Contains(arc.Address) || (byName.TryGetValue(curve.Address, out var namedArc) && namedArc != arc.Address))
                    continue;
                var start = oldPoints[arc.Points[1]].Position;
                var end = oldPoints[arc.Points[2]].Position;
                var center = oldPoints[arc.Center].Position;
                var deviation = 1e-3 * arc.Radius;
                var forward = start.DistanceTo(a) <= deviation && end.DistanceTo(b) <= deviation;
                var reverse = start.DistanceTo(b) <= deviation && end.DistanceTo(a) <= deviation;
                if (forward == reverse)
                    continue;
                samples ??= SampleProjectionSpline(projection, curve.Address, cancellationToken);
                if (samples.Count == 0 || (remaining -= samples.Count) < 0)
                    break;
                var startRadial = start.OffsetFrom(center);
                var slack = deviation / arc.Radius;
                var sweep = SketchArc2d.CounterclockwiseSweep(startRadial, end.OffsetFrom(center));
                if (samples.Exists(point =>
                {
                    var turn = SketchArc2d.CounterclockwiseSweep(startRadial, point.OffsetFrom(center));
                    return Math.Abs(point.DistanceTo(center) - arc.Radius) > deviation || (turn > sweep + slack && turn < Math.Tau - slack);
                }) || !b.OffsetFrom(a).TryUnitize(out var along))
                    continue;
                var middle = new Point2d((a.X + b.X) / 2, (a.Y + b.Y) / 2);
                var shift = along.Dot(center.OffsetFrom(middle));
                var projected = new Point2d(center.X - shift * along.X, center.Y - shift * along.Y);
                if (!IsCoordinateValid(projected.X) || !IsCoordinateValid(projected.Y) || projected.DistanceTo(a) <= ResidualTolerance)
                    continue;
                ambiguous |= best.HasValue;
                best = new(arc, projected, forward ? curve.Start : curve.End, forward ? curve.End : curve.Start);
            }
            if (!ambiguous && best is { } found)
            {
                used.Add(found.Previous.Address);
                recovered.Add(curve.Address, found);
            }
        }
        return recovered;
    }

    private static List<Point2d> SampleProjectionSpline(SketchSolveRequest2d projection, SketchCurveRef2d address,
        CancellationToken cancellationToken)
    {
        const int SamplesPerSpan = 24;
        try
        {
            BSplineCurve curve;
            if (address.Kind == SketchCurveKind2d.FitSpline)
            {
                var fit = projection.FitSplines[address.Index];
                if (fit.Points.Length > MaximumControlPoints || fit.TangentHandles.AsSpan().Length > MaximumControlPoints)
                    return [];
                curve = SketchFitSplineGeometry.Build(fit, projection.Points).Curve;
            }
            else
            {
                var control = projection.ControlSplines[address.Index];
                if (control.Points.Length > MaximumControlPoints || control.Degree is < 1 or > SketchControlSplineGeometry.MaximumDegree)
                    return [];
                var points = new Point3d[control.Points.Length];
                for (var index = 0; index < points.Length; index++)
                {
                    var point = projection.Points[control.Points[index]].Position;
                    points[index] = new(point.X, point.Y, 0);
                }
                curve = SketchControlSplineGeometry.Build(control, points);
            }
            var result = new List<Point2d>();
            foreach (var span in SketchControlSplineGeometry.GetSamplingSpans(curve))
            {
                cancellationToken.ThrowIfCancellationRequested();
                for (var index = 0; index <= SamplesPerSpan; index++)
                {
                    var point = curve.Evaluate(span.ParameterAt((double)index / SamplesPerSpan),
                        index == SamplesPerSpan ? SplineKnotSide.Left : SplineKnotSide.Right);
                    result.Add(new(point.X, point.Y));
                }
            }
            return result;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or InvalidOperationException)
        {
            return [];
        }
    }

    private readonly record struct RecoveredProjectedArc(LinkCurve Previous, Point2d Center, int Start, int End);

    private static bool CoversCircle(LinkCurve[] group, SketchPoint2d[] points, Point2d center, double radius, double tolerance)
    {
        var startCount = new HashSet<int>();
        var endCount = new HashSet<int>();
        var total = 0d;
        foreach (var arc in group)
        {
            var a = arc.Points[1];
            var b = arc.Points[2];
            var start = points[a].Position.OffsetFrom(center);
            var end = points[b].Position.OffsetFrom(center);
            if (!startCount.Add(a) || !endCount.Add(b) || Math.Abs(start.Length - radius) > tolerance ||
                Math.Abs(end.Length - radius) > tolerance)
                return false;
            total += SketchArc2d.CounterclockwiseSweep(start, end);
        }
        return startCount.SetEquals(endCount) && Math.Abs(total - Math.Tau) <= LinkMatchTolerance;
    }

    private static SketchCurveRef2d? SelectCircle(LinkCurve[] circles, ReadOnlySpan<SketchPoint2d> points,
        Dictionary<SketchCurveRef2d, LinkCurve[]> claimed, Point2d center, double radius, double tolerance, bool single)
    {
        SketchCurveRef2d? nearby = null;
        SketchCurveRef2d? sameSize = null;
        var best = double.PositiveInfinity;
        var radiusCount = 0;
        foreach (var circle in circles)
        {
            if (claimed.ContainsKey(circle.Address))
                continue;
            var deviation = Math.Abs(radius - circle.Radius);
            if (points[circle.Center].Position.DistanceTo(center) <= tolerance && deviation < best)
            {
                best = deviation;
                nearby = circle.Address;
            }
            if (deviation <= tolerance)
            {
                sameSize = circle.Address;
                radiusCount++;
            }
        }
        if (nearby is not null)
            return nearby;
        if (radiusCount == 1)
            return sameSize;
        return single && !claimed.ContainsKey(circles[0].Address) ? circles[0].Address : null;
    }
}
