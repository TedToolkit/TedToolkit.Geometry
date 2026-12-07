using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

internal static class SketchConstraintAddressMap2d
{
    internal readonly record struct FreeformMaps(int[]? Conics, int[]? Ellipses, int[]? ControlSplines, int[]? FitSplines);
    internal sealed record LinkRemap(Dictionary<SketchCurveRef2d, SketchLinkCurveRebinding2d> Curves,
        Dictionary<int, SketchCurveRef2d> ArcEnds, bool[] OwnedPoints)
    {
        public List<SketchConstraintRef2d> Removed { get; } = [];
    }

    internal static SketchSolveRequest2d Remap(SketchSolveRequest2d authored, SketchSolveRequest2d geometry,
        int[] pointMap, int[] segmentMap, int[] circleMap, int[] arcMap, CancellationToken cancellationToken,
        out bool removedConstraint, FreeformMaps? freeform = null, LinkRemap? link = null)
    {
        SketchConstraintSolver.ValidateConstraintOrder(authored, cancellationToken);
        var removed = false;
        var remappedOrder = authored.ConstraintOrder.IsEmpty ? null : new Dictionary<SketchConstraintRef2d, SketchConstraintRef2d>();
        var endpointIncidences = new List<(int Previous, PointCurveConstraint2d Constraint)>();
        var roundDimensions = new List<(int Previous, CircleConstraint2d Constraint)>();
        var (conics, conicMap) = RebindCurves<SketchConic2d>(authored.Conics, geometry.Conics, freeform?.Conics, conic =>
        {
            var start = Map(pointMap, conic.Start);
            var apex = Map(pointMap, conic.Apex);
            var end = Map(pointMap, conic.End);
            return start < 0 || apex < 0 || end < 0 ? null : conic with { Start = start, Apex = apex, End = end };
        }, cancellationToken);
        var (ellipses, ellipseMap) = RebindCurves<SketchEllipse2d>(authored.Ellipses, geometry.Ellipses, freeform?.Ellipses, ellipse =>
        {
            var center = Map(pointMap, ellipse.Center);
            var end = Map(pointMap, ellipse.MajorAxisEnd);
            return center < 0 || end < 0 ? null : ellipse with { Center = center, MajorAxisEnd = end };
        }, cancellationToken);
        var (splines, splineMap) = RebindCurves<SketchControlSpline2d>(authored.ControlSplines, geometry.ControlSplines,
            freeform?.ControlSplines, spline => MapPoints(spline.Points) is { } points ? spline with { Points = points } : null,
            cancellationToken);
        var (fits, fitMap) = RebindCurves<SketchFitSpline2d>(authored.FitSplines, geometry.FitSplines, freeform?.FitSplines,
            spline => MapPoints(spline.Points) is { } points && MapPoints(spline.TangentHandles) is { } handles
                ? spline with { Points = points, TangentHandles = handles } : null,
            cancellationToken);
        var pointConstraints = Remap<PointConstraint2d>(authored.PointConstraints, SketchConstraintFamily2d.Point, relation =>
        {
            var first = Map(pointMap, relation.First);
            var second = Map(pointMap, relation.Second);
            return first < 0 || second < 0 ? null : relation with { First = first, Second = second };
        }, link is null ? null : ConvertCoincidence);
        var segmentConstraints = Remap<SegmentConstraint2d>(authored.SegmentConstraints, SketchConstraintFamily2d.Segment, relation =>
        {
            var segment = Map(segmentMap, relation.Segment);
            var curve = new SketchCurveRef2d(SketchCurveKind2d.Segment, relation.Segment);
            if (segment < 0 || (relation.Kind == SegmentConstraintKind.Length && Partial(curve)))
                return null;
            var value = relation.Kind == SegmentConstraintKind.Angle && Reversed(curve) ?
                SketchAngles2d.Wrap(relation.Value + Math.PI) : relation.Value;
            return relation with { Segment = segment, Value = value };
        });
        var segmentRelations = Remap<SegmentRelation2d>(authored.SegmentRelations, SketchConstraintFamily2d.SegmentRelation, relation =>
        {
            var first = Map(segmentMap, relation.First);
            var second = Map(segmentMap, relation.Second);
            var symmetric = relation.Kind == SegmentRelationKind.Symmetric;
            var axis = symmetric ? Map(segmentMap, relation.Axis) : relation.Axis;
            var a = new SketchCurveRef2d(SketchCurveKind2d.Segment, relation.First);
            var b = new SketchCurveRef2d(SketchCurveKind2d.Segment, relation.Second);
            if (first < 0 || second < 0 || (symmetric && axis < 0) ||
                (relation.Kind == SegmentRelationKind.EqualLength && (Partial(a) || Partial(b))))
                return null;
            var value = relation.Kind == SegmentRelationKind.Angle && (Reversed(a) != Reversed(b)) ?
                SketchAngles2d.Wrap(relation.Value + Math.PI) : relation.Value;
            return relation with { First = first, Second = second, Axis = axis, Value = value };
        });
        var circleConstraints = Remap<CircleConstraint2d>(authored.CircleConstraints, SketchConstraintFamily2d.Circle, relation =>
        {
            var first = Map(circleMap, relation.First);
            var isPair = relation.Kind is CircleConstraintKind.Concentric or CircleConstraintKind.EqualRadius;
            var second = isPair ? Map(circleMap, relation.Second) : relation.Second;
            return first < 0 || (isPair && second < 0) ? null : relation with { First = first, Second = second };
        });
        var arcConstraints = Remap<ArcConstraint2d>(authored.ArcConstraints, SketchConstraintFamily2d.Arc, relation =>
        {
            var arc = Map(arcMap, relation.Arc);
            if (arc < 0)
                return null;
            var value = relation.Kind == ArcConstraintKind.Sweep && Reversed(new(SketchCurveKind2d.Arc, relation.Arc))
                ? -relation.Value : relation.Value;
            return relation with { Arc = arc, Value = value };
        }, link is null ? null : ConvertArcDimension);
        var ellipseRadii = Remap<EllipseRadiusConstraint2d>(authored.EllipseRadii, SketchConstraintFamily2d.EllipseRadius, relation =>
        {
            var ellipse = Map(ellipseMap, relation.Ellipse);
            return ellipse < 0 ? null : relation with { Ellipse = ellipse };
        });
        var pointCurves = Remap<PointCurveConstraint2d>(authored.PointCurveConstraints, SketchConstraintFamily2d.PointCurve, relation =>
        {
            var point = Map(pointMap, relation.Point);
            var curve = MapCurve(relation.Curve);
            var symmetric = relation.Kind == PointCurveConstraintKind.Symmetric;
            var other = symmetric ? Map(pointMap, relation.OtherPoint) : relation.OtherPoint;
            var needsExtent = relation.Kind is PointCurveConstraintKind.Midpoint or PointCurveConstraintKind.PointAlong;
            if (point < 0 || curve.Index < 0 || (symmetric && other < 0) || (needsExtent && Partial(relation.Curve)) ||
                (curve.Kind != relation.Curve.Kind && !Supports(relation.Kind, curve.Kind)))
                return null;
            var value = relation.Kind == PointCurveConstraintKind.PointAlong && Reversed(relation.Curve)
                ? 1 - relation.Value : relation.Value;
            return relation with { Point = point, Curve = curve, OtherPoint = other, Value = value };
        });
        var curvePairs = Remap<CurvePairConstraint2d>(authored.CurvePairConstraints, SketchConstraintFamily2d.CurvePair, relation =>
        {
            var first = MapCurve(relation.First);
            var second = MapCurve(relation.Second);
            if (first.Index < 0 || second.Index < 0 || (link is not null && first == second) ||
                (relation.Kind is CurvePairConstraintKind.SlotOverallLength or CurvePairConstraintKind.Smooth &&
                    (Partial(relation.First) || Partial(relation.Second))) ||
                ((first.Kind != relation.First.Kind || second.Kind != relation.Second.Kind) && !SupportsPair(relation.Kind, first.Kind, second.Kind)))
                return null;
            return relation with { First = first, Second = second };
        });
        var patternPoints = Remap<SketchPatternPoint2d>(authored.PatternPoints, SketchConstraintFamily2d.PatternPoint, relation =>
        {
            var seed = Map(pointMap, relation.Seed);
            var copy = Map(pointMap, relation.Copy);
            var center = relation.Center == -1 ? -1 : Map(pointMap, relation.Center);
            var firstDirection = RemapDirection(relation.FirstDirection);
            var secondDirection = RemapDirection(relation.SecondDirection);
            if (seed < 0 || copy < 0 || (relation.Center != -1 && center < 0) || firstDirection is { Segment: < 0 } || secondDirection is { Segment: < 0 })
                return null;
            return relation with { Seed = seed, Copy = copy, Center = center, FirstDirection = firstDirection, SecondDirection = secondDirection };
        });
        if (endpointIncidences.Count != 0)
        {
            var next = pointCurves.Length;
            foreach (var (previous, _) in endpointIncidences)
                remappedOrder?.Add(new(SketchConstraintFamily2d.Point, previous), new(SketchConstraintFamily2d.PointCurve, next++));
            pointCurves = [.. pointCurves, .. endpointIncidences.Select(value => value.Constraint)];
        }
        if (roundDimensions.Count != 0)
        {
            var next = circleConstraints.Length;
            foreach (var (previous, _) in roundDimensions)
                remappedOrder?.Add(new(SketchConstraintFamily2d.Arc, previous), new(SketchConstraintFamily2d.Circle, next++));
            circleConstraints = [.. circleConstraints, .. roundDimensions.Select(value => value.Constraint)];
        }

        var order = new List<SketchConstraintRef2d>();
        foreach (var address in authored.ConstraintOrder)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (remappedOrder!.TryGetValue(address, out var mapped))
                order.Add(mapped);
        }
        if (link is not null)
        {
            var generated = new List<PointCurveConstraint2d>();
            foreach (var (oldPoint, circle) in link.ArcEnds)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var point = Map(pointMap, oldPoint);
                if (point < 0)
                    continue;
                if (remappedOrder is not null)
                    order.Add(new(SketchConstraintFamily2d.PointCurve, pointCurves.Length + generated.Count));
                generated.Add(new(PointCurveConstraintKind.OnCurve, point, circle));
            }
            if (generated.Count != 0)
                pointCurves = [.. pointCurves, .. generated];
        }

        removedConstraint = removed;
        return new(geometry.Points)
        {
            Segments = geometry.Segments, Circles = geometry.Circles, Arcs = geometry.Arcs, Conics = conics,
            Ellipses = ellipses, EllipseRadii = ellipseRadii,
            ControlSplines = splines, FitSplines = fits,
            PointConstraints = pointConstraints, SegmentConstraints = segmentConstraints, SegmentRelations = segmentRelations,
            CircleConstraints = circleConstraints, ArcConstraints = arcConstraints, PointCurveConstraints = pointCurves,
            CurvePairConstraints = curvePairs, PatternPoints = patternPoints, ConstraintOrder = order.ToArray(),
        };

        SketchCurveRef2d MapCurve(SketchCurveRef2d curve) => link is not null && link.Curves.TryGetValue(curve, out var match)
            ? match.Current : curve with { Index = Map(CurveMap(curve.Kind), curve.Index) };

        bool Partial(SketchCurveRef2d curve) => link is not null && link.Curves.TryGetValue(curve, out var match) && match.IsPartial;
        bool Reversed(SketchCurveRef2d curve) => link is not null && link.Curves.TryGetValue(curve, out var match) && match.IsReversed;

        bool ConvertCoincidence(PointConstraint2d relation, int index)
        {
            if (relation.Kind != PointConstraintKind.Coincident)
                return false;
            return MoveEnd(relation.First, relation.Second) || MoveEnd(relation.Second, relation.First);

            bool MoveEnd(int end, int other)
            {
                if (!link!.ArcEnds.TryGetValue(end, out var circle) || Map(pointMap, other) < 0 || link.OwnedPoints[other])
                    return false;
                endpointIncidences.Add((index, new(PointCurveConstraintKind.OnCurve, pointMap[other], circle)));
                return true;
            }
        }

        bool ConvertArcDimension(ArcConstraint2d relation, int index)
        {
            var curve = MapCurve(new(SketchCurveKind2d.Arc, relation.Arc));
            if (curve.Kind != SketchCurveKind2d.Circle || relation.Kind is not (ArcConstraintKind.Radius or ArcConstraintKind.Diameter))
                return false;
            var kind = relation.Kind == ArcConstraintKind.Radius ? CircleConstraintKind.Radius : CircleConstraintKind.Diameter;
            roundDimensions.Add((index, new(kind, curve.Index) { Value = relation.Value }));
            return true;
        }

        int[] CurveMap(SketchCurveKind2d kind) => kind switch
        {
            SketchCurveKind2d.Segment => segmentMap,
            SketchCurveKind2d.Circle => circleMap,
            SketchCurveKind2d.Arc => arcMap,
            SketchCurveKind2d.Conic => conicMap,
            SketchCurveKind2d.Ellipse => ellipseMap,
            SketchCurveKind2d.ControlSpline => splineMap,
            SketchCurveKind2d.FitSpline => fitMap,
            _ => throw new ArgumentOutOfRangeException(nameof(authored), "A constraint uses an unknown curve collection."),
        };

        ImmutableArray<int>? MapPoints(ImmutableArray<int> original)
        {
            if (original.IsDefaultOrEmpty)
                return original;

            var mapped = ImmutableArray.CreateBuilder<int>(original.Length);
            foreach (var point in original)
            {
                var index = Map(pointMap, point);
                if (index < 0)
                    return null;
                mapped.Add(index);
            }

            return mapped.MoveToImmutable();
        }

        SketchPatternDirection2d? RemapDirection(SketchPatternDirection2d? direction)
        {
            if (direction is not { } value)
                return null;
            var offset = Reversed(new(SketchCurveKind2d.Segment, value.Segment)) ? value.Offset * -1 : value.Offset;
            return value with { Segment = Map(segmentMap, value.Segment), Offset = offset };
        }

        T[] Remap<T>(ReadOnlySpan<T> source, SketchConstraintFamily2d family, Func<T, T?> remap,
            Func<T, int, bool>? convert = null) where T : struct
        {
            if (source.IsEmpty)
                return [];
            var mapped = new List<T>(source.Length);
            for (var index = 0; index < source.Length; index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (convert?.Invoke(source[index], index) == true)
                    continue;
                if (remap(source[index]) is not { } constraint)
                {
                    removed = true;
                    link?.Removed.Add(new(family, index));
                    continue;
                }

                remappedOrder?.Add(new(family, index), new(family, mapped.Count));
                mapped.Add(constraint);
            }
            return mapped.ToArray();
        }
    }

    private static bool Supports(PointCurveConstraintKind kind, SketchCurveKind2d curve) => kind switch
    {
        PointCurveConstraintKind.OnCurve => true,
        PointCurveConstraintKind.LineDistance or PointCurveConstraintKind.LinearDiameter or PointCurveConstraintKind.Symmetric =>
            curve == SketchCurveKind2d.Segment,
        PointCurveConstraintKind.RoundDistance => IsRound(curve),
        _ => false,
    };

    private static bool SupportsPair(CurvePairConstraintKind kind, SketchCurveKind2d first, SketchCurveKind2d second) => kind switch
    {
        CurvePairConstraintKind.Tangent => first != SketchCurveKind2d.Segment || second != SketchCurveKind2d.Segment,
        CurvePairConstraintKind.LineRoundDistance => (first == SketchCurveKind2d.Segment && IsRound(second)) ||
            (second == SketchCurveKind2d.Segment && IsRound(first)),
        CurvePairConstraintKind.RoundDistance or CurvePairConstraintKind.EqualRadius or CurvePairConstraintKind.Concentric =>
            IsRound(first) && IsRound(second),
        _ => false,
    };

    private static bool IsRound(SketchCurveKind2d kind) => kind is SketchCurveKind2d.Circle or SketchCurveKind2d.Arc;

    private static (T[] Curves, int[] Map) RebindCurves<T>(ReadOnlySpan<T> authored, ReadOnlySpan<T> current,
        int[]? snapshotMap, Func<T, T?> rebind, CancellationToken cancellationToken) where T : struct
    {
        var snapshotLength = snapshotMap?.Length ?? 0;
        var originals = authored.IsEmpty && snapshotMap is null ? current : authored;
        var map = InitializeMap(Math.Max(originals.Length, snapshotLength), 0);
        var curves = new List<T>();
        if (snapshotMap is not null)
        {
            snapshotMap.CopyTo(map, 0);
            foreach (var curve in current)
                curves.Add(curve);
        }

        for (var index = snapshotLength; index < originals.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (rebind(originals[index]) is not { } curve)
                continue;
            map[index] = curves.Count;
            curves.Add(curve);
        }
        return (curves.ToArray(), map);
    }

    internal static int[] InitializeMap(int length, int baseCount)
    {
        var map = new int[length];
        for (var index = 0; index < baseCount; index++)
            map[index] = index;
        map.AsSpan(baseCount).Fill(-1);
        return map;
    }

    private static int Map(int[] map, int index) => (uint)index < (uint)map.Length
        ? map[index] : throw new ArgumentOutOfRangeException(nameof(index), "A constraint address is outside the previous geometry.");
}
