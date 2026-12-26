using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    /// <summary>Replaces a projected link and reconnects the authored geometry and constraints that depend on it.</summary>
    /// <param name="authored">The previous sketch, including its linked geometry, authored constraints, and last accepted positions.</param>
    /// <param name="linkedPoints">The old point addresses owned by the replaced link.</param>
    /// <param name="linkedCurves">The old curve addresses owned by the replaced link. All of their defining points must belong to the link.</param>
    /// <param name="replacement">The current projection with local addresses and shared point indices at shared vertices. Its points and curves become fixed.</param>
    /// <param name="namedMatches">Known one-to-one correspondences between whole projected edges.</param>
    /// <param name="dependentSources">Previous curve addresses used outside the authored constraints, such as offset sources.</param>
    /// <param name="cancellationToken">The token to observe during matching and remapping.</param>
    /// <returns>The rebuilt request, identity correspondence, and retired constraint addresses. The original request remains usable.</returns>
    /// <remarks>
    /// Solve the returned request to accept its new positions. Retain the previous request until that solve succeeds.
    /// An unmatched linked point used as an endpoint or control by an authored curve becomes a free point at its stored position.
    /// When a finite edge is trimmed, supporting-geometry constraints can follow a surviving piece.
    /// </remarks>
    /// <exception cref="ArgumentException">An address is repeated, or an owned curve refers outside the linked points.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An address, constraint order, or coordinate is invalid.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public static SketchLinkRebuild2d RebindProjectedLink(SketchSolveRequest2d authored, ReadOnlySpan<int> linkedPoints,
        ReadOnlySpan<SketchCurveRef2d> linkedCurves, SketchSolveRequest2d replacement,
        ReadOnlySpan<SketchLinkedCurveMatch2d> namedMatches = default, ReadOnlySpan<SketchCurveRef2d> dependentSources = default,
        CancellationToken cancellationToken = default)
    {
        TryRebindProjectedLink(authored, linkedPoints, linkedCurves, replacement, namedMatches, dependentSources,
            closedFace: false, cancellationToken, out var result);
        return result;
    }

    /// <summary>Rebinds the complete projection of a face, including the identities of nested analytic boundaries.</summary>
    /// <param name="authored">The previous sketch, including its linked geometry and constraints.</param>
    /// <param name="linkedPoints">The point addresses owned by the previous face projection.</param>
    /// <param name="linkedCurves">The curve addresses owned by the previous face projection.</param>
    /// <param name="replacement">The current projection with shared point indices at shared vertices.</param>
    /// <param name="result">The rebuilt request and its old-to-new correspondence on success, otherwise empty.</param>
    /// <param name="namedMatches">Known one-to-one correspondences between whole projected edges.</param>
    /// <param name="dependentSources">Previous curve addresses used by other associations.</param>
    /// <param name="cancellationToken">The token to observe during matching and remapping.</param>
    /// <returns>Whether the face can be rebound. On refusal, the previous request remains available.</returns>
    /// <remarks>
    /// Analytic faces that cross, touch without a shared corner, or have ambiguous boundary correspondences are refused.
    /// Use <see cref="RebindProjectedLink"/> for open sections and projections with deliberately omitted edges.
    /// Solve the rebuilt request before accepting the new positions.
    /// </remarks>
    /// <exception cref="ArgumentException">An address is repeated, or an owned curve refers outside the linked points.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An address, constraint order, or coordinate is invalid.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public static bool TryRebindProjectedFace(SketchSolveRequest2d authored, ReadOnlySpan<int> linkedPoints,
        ReadOnlySpan<SketchCurveRef2d> linkedCurves, SketchSolveRequest2d replacement, out SketchLinkRebuild2d result,
        ReadOnlySpan<SketchLinkedCurveMatch2d> namedMatches = default, ReadOnlySpan<SketchCurveRef2d> dependentSources = default,
        CancellationToken cancellationToken = default) =>
        TryRebindProjectedLink(authored, linkedPoints, linkedCurves, replacement, namedMatches, dependentSources,
            closedFace: true, cancellationToken, out result);

    private static bool TryRebindProjectedLink(SketchSolveRequest2d authored, ReadOnlySpan<int> linkedPoints,
        ReadOnlySpan<SketchCurveRef2d> linkedCurves, SketchSolveRequest2d replacement,
        ReadOnlySpan<SketchLinkedCurveMatch2d> namedMatches, ReadOnlySpan<SketchCurveRef2d> dependentSources,
        bool closedFace, CancellationToken cancellationToken, out SketchLinkRebuild2d result)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var allOld = DescribeLinkCurves(authored, cancellationToken);
        var fresh = DescribeLinkCurves(replacement, cancellationToken).ToArray();
        var oldPoints = authored.Points.ToArray();
        var freshPoints = replacement.Points.ToArray();
        var ownedPoints = linkedPoints.ToArray();
        var owned = new bool[oldPoints.Length];
        foreach (var point in ownedPoints)
        {
            if ((uint)point >= (uint)owned.Length)
                throw new ArgumentOutOfRangeException(nameof(linkedPoints));
            if (owned[point])
                throw new ArgumentException("A point can be owned by the link only once.", nameof(linkedPoints));
            owned[point] = true;
        }
        Array.Sort(ownedPoints);
        var ownedCurves = new HashSet<SketchCurveRef2d>();
        foreach (var curve in linkedCurves)
        {
            if (!ContainsCurve(authored, curve))
                throw new ArgumentOutOfRangeException(nameof(linkedCurves));
            if (!ownedCurves.Add(curve))
                throw new ArgumentException("A curve can be owned by the link only once.", nameof(linkedCurves));
        }
        var old = allOld.Where(curve => ownedCurves.Contains(curve.Address)).ToArray();
        if (old.Any(curve => curve.Points.Any(point => !owned[point])))
            throw new ArgumentException("A linked curve's defining points must all belong to its link.", nameof(linkedPoints));
        var namedOld = new HashSet<SketchCurveRef2d>();
        var namedFresh = new HashSet<SketchCurveRef2d>();
        foreach (var match in namedMatches)
        {
            if (!ownedCurves.Contains(match.Previous) || !ContainsCurve(replacement, match.Replacement))
                throw new ArgumentOutOfRangeException(nameof(namedMatches), "A named match refers outside the projected link.");
            if (!namedOld.Add(match.Previous) || !namedFresh.Add(match.Replacement))
                throw new ArgumentException("Named edge matches must be one-to-one.", nameof(namedMatches));
        }
        foreach (var point in freshPoints)
            if (!IsCoordinateValid(point.Position.X) || !IsCoordinateValid(point.Position.Y))
                throw new ArgumentOutOfRangeException(nameof(replacement), "A projected point is outside the supported range.");

        if ((closedFace && namedMatches.IsEmpty &&
            KeepProjectedCirclePartition(authored, oldPoints, ownedPoints, old, freshPoints, fresh, cancellationToken,
                out var expanded, out var expandedMatches)) ||
            PreserveProjectedArcs(old, oldPoints, fresh, replacement, namedMatches, cancellationToken,
                out expanded, out expandedMatches))
        {
            replacement = expanded;
            fresh = DescribeLinkCurves(replacement, cancellationToken).ToArray();
            freshPoints = replacement.Points.ToArray();
            namedMatches = expandedMatches;
        }

        var usedPoints = new bool[oldPoints.Length];
        var usedCurves = new HashSet<SketchCurveRef2d>();
        ReadLinkOperands(authored, usedPoints, usedCurves, cancellationToken);
        foreach (var curve in dependentSources)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!ContainsCurve(authored, curve))
                throw new ArgumentOutOfRangeException(nameof(dependentSources), "A dependency refers to an unknown curve.");
            usedCurves.Add(curve);
        }
        foreach (var curve in allOld)
            if (!ownedCurves.Contains(curve.Address) || usedCurves.Contains(curve.Address))
                foreach (var point in curve.Points)
                    usedPoints[point] = true;
        int[]? pointMatches = null;
        ProjectedCurveMatch?[]? curveMatches = null;
        if (closedFace && !TryMatchProjectedFace(oldPoints, freshPoints, ownedPoints, old, fresh, namedMatches.IsEmpty,
            cancellationToken, out pointMatches, out curveMatches))
        {
            result = default;
            return false;
        }
        if (pointMatches is null || curveMatches is null)
            (pointMatches, curveMatches) = MatchProjectedLink(oldPoints, freshPoints, ownedPoints, old, fresh,
                namedMatches, usedPoints, usedCurves, cancellationToken);
        else
            PreserveSharedFaceCorners(oldPoints, freshPoints, ownedPoints, fresh, pointMatches);

        var builder = new LinkGeometryBuilder();
        var pointMap = SketchConstraintAddressMap2d.InitializeMap(oldPoints.Length, 0);
        for (var index = 0; index < oldPoints.Length; index++)
            if (!owned[index])
            {
                pointMap[index] = builder.Points.Count;
                builder.Points.Add(oldPoints[index]);
            }

        var firstReplacementPoint = builder.Points.Count;
        foreach (var point in freshPoints)
            builder.Points.Add(point with { IsFixed = true });
        foreach (var index in ownedPoints)
            if (pointMatches[index] >= 0)
                pointMap[index] = firstReplacementPoint + pointMatches[index];

        var arcEnds = new Dictionary<int, SketchCurveRef2d>();
        var newCurves = new SketchCurveRef2d[fresh.Length];
        var curveMap = new Dictionary<SketchCurveRef2d, SketchLinkCurveRebinding2d>();
        foreach (var curve in allOld)
        {
            if (ownedCurves.Contains(curve.Address))
                continue;
            foreach (var point in curve.Points)
                if (pointMap[point] < 0)
                {
                    pointMap[point] = builder.Points.Count;
                    builder.Points.Add(oldPoints[point] with { IsFixed = false });
                }
            var address = builder.Append(authored, curve.Address, point => pointMap[point], linked: false);
            curveMap.Add(curve.Address, new(curve.Address, address, false, false, true));
        }
        for (var index = 0; index < fresh.Length; index++)
            newCurves[index] = builder.Append(replacement, fresh[index].Address, point => firstReplacementPoint + point, linked: true);

        var identityClaims = new HashSet<int>();
        foreach (var index in Enumerable.Range(0, old.Length).OrderBy(index => curveMatches[index]?.Partial ?? true)
            .ThenByDescending(index => usedCurves.Contains(old[index].Address)))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (curveMatches[index] is not { } match)
                continue;
            var previous = old[index];
            var current = newCurves[match.Replacement];
            curveMap.Add(previous.Address, new(previous.Address, current, match.Partial, match.Reversed,
                identityClaims.Add(match.Replacement)));
            if (previous.Address.Kind == SketchCurveKind2d.Arc && current.Kind == SketchCurveKind2d.Circle)
            {
                if (pointMatches[previous.Start] < 0)
                    arcEnds.TryAdd(previous.Start, current);
                if (pointMatches[previous.End] < 0)
                    arcEnds.TryAdd(previous.End, current);
            }
        }

        int[] Map(SketchCurveKind2d kind, int count)
        {
            var map = SketchConstraintAddressMap2d.InitializeMap(count, 0);
            for (var index = 0; index < count; index++)
                if (curveMap.TryGetValue(new(kind, index), out var match) && match.Current.Kind == kind)
                    map[index] = match.Current.Index;
            return map;
        }

        var maps = new SketchConstraintAddressMap2d.FreeformMaps(Map(SketchCurveKind2d.Conic, authored.Conics.Length),
            Map(SketchCurveKind2d.Ellipse, authored.Ellipses.Length), Map(SketchCurveKind2d.ControlSpline, authored.ControlSplines.Length),
            Map(SketchCurveKind2d.FitSpline, authored.FitSplines.Length));
        var changes = new SketchConstraintAddressMap2d.LinkRemap(curveMap, arcEnds, owned);
        var request = SketchConstraintAddressMap2d.Remap(authored, builder.ToRequest(), pointMap,
            Map(SketchCurveKind2d.Segment, authored.Segments.Length), Map(SketchCurveKind2d.Circle, authored.Circles.Length),
            Map(SketchCurveKind2d.Arc, authored.Arcs.Length), cancellationToken, out _, maps, changes);
        result = new(request, ImmutableArray.Create(pointMap), [.. curveMap.Values.OrderBy(match => match.Previous.Kind)
            .ThenBy(match => match.Previous.Index)], [.. changes.Removed.OrderBy(address => address.Family).ThenBy(address => address.Index)],
            [.. Enumerable.Range(firstReplacementPoint, freshPoints.Length)], ImmutableArray.Create(newCurves));
        return true;
    }

    private static void ReadLinkOperands(SketchSolveRequest2d request, bool[] points, HashSet<SketchCurveRef2d> curves,
        CancellationToken cancellationToken)
    {
        foreach (var relation in request.PointConstraints)
        {
            Point(relation.First);
            Point(relation.Second);
        }
        foreach (var relation in request.SegmentConstraints)
            Curve(SketchCurveKind2d.Segment, relation.Segment);
        foreach (var relation in request.SegmentRelations)
        {
            Curve(SketchCurveKind2d.Segment, relation.First);
            Curve(SketchCurveKind2d.Segment, relation.Second);
            if (relation.Kind == SegmentRelationKind.Symmetric)
                Curve(SketchCurveKind2d.Segment, relation.Axis);
        }
        foreach (var relation in request.CircleConstraints)
        {
            Curve(SketchCurveKind2d.Circle, relation.First);
            if (relation.Kind is CircleConstraintKind.Concentric or CircleConstraintKind.EqualRadius)
                Curve(SketchCurveKind2d.Circle, relation.Second);
        }
        foreach (var relation in request.ArcConstraints)
            Curve(SketchCurveKind2d.Arc, relation.Arc);
        foreach (var relation in request.EllipseRadii)
            Curve(SketchCurveKind2d.Ellipse, relation.Ellipse);
        foreach (var relation in request.PointCurveConstraints)
        {
            Point(relation.Point);
            if (relation.Kind == PointCurveConstraintKind.Symmetric)
                Point(relation.OtherPoint);
            Curve(relation.Curve.Kind, relation.Curve.Index);
        }
        foreach (var relation in request.CurvePairConstraints)
        {
            Curve(relation.First.Kind, relation.First.Index);
            Curve(relation.Second.Kind, relation.Second.Index);
        }
        foreach (var relation in request.PatternPoints)
        {
            Point(relation.Seed);
            Point(relation.Copy);
            if (relation.Center >= 0)
                Point(relation.Center);
            if (relation.FirstDirection is { } first)
                Curve(SketchCurveKind2d.Segment, first.Segment);
            if (relation.SecondDirection is { } second)
                Curve(SketchCurveKind2d.Segment, second.Segment);
        }

        void Point(int point)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if ((uint)point >= (uint)points.Length)
                throw new ArgumentOutOfRangeException(nameof(request), "A constraint refers to an unknown point.");
            points[point] = true;
        }

        void Curve(SketchCurveKind2d kind, int index)
        {
            cancellationToken.ThrowIfCancellationRequested();
            curves.Add(new(kind, index));
        }
    }
}
