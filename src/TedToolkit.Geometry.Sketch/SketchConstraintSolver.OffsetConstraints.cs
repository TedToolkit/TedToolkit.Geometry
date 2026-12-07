using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private sealed class OffsetConstraints
    {
        private readonly PointConstraint2d[] _points;
        private readonly SegmentConstraint2d[] _segments;
        private readonly SegmentRelation2d[] _lines;
        private readonly CircleConstraint2d[] _circles;
        private readonly ArcConstraint2d[] _arcs;
        private readonly SketchConic2d[] _conics;
        private readonly EllipseRadiusConstraint2d[] _ellipseRadii;
        private readonly SketchControlSpline2d[] _controlSplines;
        private readonly SketchFitSpline2d[] _fitSplines;
        private readonly PointCurveConstraint2d[] _pointCurves;
        private readonly CurvePairConstraint2d[] _curvePairs;
        private readonly SketchPatternPoint2d[] _patterns;
        private readonly SketchConstraintRef2d[] _order;
        private readonly Dictionary<SketchConstraintRef2d, SketchConstraintRef2d> _fullToStage = [];
        private readonly Dictionary<SketchConstraintRef2d, SketchConstraintRef2d> _stageToFull = [];

        public OffsetConstraints(SketchSolveRequest2d request, OffsetGeometry geometry, bool sourceOnly, CancellationToken cancellationToken,
            bool walking = false)
        {
            _conics = request.Conics.ToArray();
            _controlSplines = request.ControlSplines.ToArray();
            _fitSplines = request.FitSplines.ToArray();
            var shapes = new OffsetOperands(request.Segments.ToArray(), request.Circles.ToArray(), request.Arcs.ToArray(),
                _conics, request.Ellipses.ToArray(), _controlSplines, _fitSplines, geometry);
            var held = walking ? geometry.CompleteHolds : null;
            _points = Select(request.PointConstraints, SketchConstraintFamily2d.Point,
                relation => (sourceOnly && (geometry.OwnsPoint(relation.First) || geometry.OwnsPoint(relation.Second))) ||
                    (HeldPoint(relation.First) && HeldPoint(relation.Second)));
            _segments = Select(request.SegmentConstraints, SketchConstraintFamily2d.Segment,
                relation => (sourceOnly && shapes.Segment(relation.Segment)) || HeldSegment(relation.Segment));
            _lines = Select(request.SegmentRelations, SketchConstraintFamily2d.SegmentRelation,
                relation => geometry.IsOffsetParallel(relation) || (sourceOnly && (shapes.Segment(relation.First) || shapes.Segment(relation.Second) ||
                    (relation.Kind == SegmentRelationKind.Symmetric && shapes.Segment(relation.Axis)))) ||
                    (HeldSegment(relation.First) && HeldSegment(relation.Second) &&
                        (relation.Kind != SegmentRelationKind.Symmetric || HeldSegment(relation.Axis))));
            _circles = Select(request.CircleConstraints, SketchConstraintFamily2d.Circle,
                relation => (sourceOnly && (shapes.Circle(relation.First) ||
                    ((relation.Kind is CircleConstraintKind.Concentric or CircleConstraintKind.EqualRadius) && shapes.Circle(relation.Second)))) ||
                    (held is not null && shapes.CircleConstraintIsHeld(relation, held)));
            _arcs = Select(request.ArcConstraints, SketchConstraintFamily2d.Arc,
                relation => (sourceOnly && shapes.Arc(relation.Arc)) || HeldCurve(new(SketchCurveKind2d.Arc, relation.Arc)));
            _ellipseRadii = Select(request.EllipseRadii, SketchConstraintFamily2d.EllipseRadius,
                relation => sourceOnly && shapes.Curve(new(SketchCurveKind2d.Ellipse, relation.Ellipse)));
            _pointCurves = Select(request.PointCurveConstraints, SketchConstraintFamily2d.PointCurve,
                relation => (sourceOnly && (geometry.OwnsPoint(relation.Point) || shapes.Curve(relation.Curve) ||
                    (relation.Kind == PointCurveConstraintKind.Symmetric && geometry.OwnsPoint(relation.OtherPoint)))) ||
                    (HeldPoint(relation.Point) && HeldCurve(relation.Curve) &&
                        (relation.Kind != PointCurveConstraintKind.Symmetric || HeldPoint(relation.OtherPoint))));
            _curvePairs = Select(request.CurvePairConstraints, SketchConstraintFamily2d.CurvePair,
                relation => (sourceOnly && (shapes.Curve(relation.First) || shapes.Curve(relation.Second))) ||
                    (HeldCurve(relation.First) && HeldCurve(relation.Second)));
            _patterns = Select(request.PatternPoints, SketchConstraintFamily2d.PatternPoint,
                relation => (sourceOnly && (geometry.OwnsPoint(relation.Seed) || geometry.OwnsPoint(relation.Copy) || geometry.OwnsPoint(relation.Center) ||
                    DirectionTouches(relation.FirstDirection) || DirectionTouches(relation.SecondDirection))) ||
                    (HeldPoint(relation.Seed) && HeldPoint(relation.Copy) && (relation.Center < 0 || HeldPoint(relation.Center)) &&
                        DirectionHeld(relation.FirstDirection) && DirectionHeld(relation.SecondDirection)));

            var order = new List<SketchConstraintRef2d>();
            foreach (var address in request.ConstraintOrder)
                if (_fullToStage.TryGetValue(address, out var stageAddress))
                    order.Add(stageAddress);
            _order = order.ToArray();

            bool DirectionTouches(SketchPatternDirection2d? reference) => reference is { } direction && shapes.Segment(direction.Segment);
            bool HeldPoint(int point) => held is not null && (uint)point < (uint)held.Points.Length && held.Points[point];
            bool HeldSegment(int segment) => HeldCurve(new(SketchCurveKind2d.Segment, segment));
            bool HeldCurve(SketchCurveRef2d curve) => held is not null && shapes.IsHeld(curve, held);
            bool DirectionHeld(SketchPatternDirection2d? reference) => reference is not { } direction || HeldSegment(direction.Segment);

            T[] Select<T>(ReadOnlySpan<T> values, SketchConstraintFamily2d family, Func<T, bool> excluded)
            {
                var staged = new List<T>(values.Length);
                for (var index = 0; index < values.Length; index++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (excluded(values[index]))
                        continue;

                    var source = new SketchConstraintRef2d(family, index);
                    var destination = new SketchConstraintRef2d(family, staged.Count);
                    _fullToStage.Add(source, destination);
                    _stageToFull.Add(destination, source);
                    staged.Add(values[index]);
                }
                return staged.ToArray();
            }
        }

        public SketchSolveRequest2d At(ReadOnlySpan<SketchPoint2d> points, ReadOnlySpan<SketchSegment2d> segments,
            ReadOnlySpan<SketchCircle2d> circles, ReadOnlySpan<SketchArc2d> arcs, ReadOnlySpan<SketchEllipse2d> ellipses) => new(points)
        {
            Segments = segments, Circles = circles, Arcs = arcs, Conics = _conics,
            Ellipses = ellipses, EllipseRadii = _ellipseRadii,
            ControlSplines = _controlSplines,
            FitSplines = _fitSplines,
            PointConstraints = _points, SegmentConstraints = _segments, SegmentRelations = _lines,
            CircleConstraints = _circles, ArcConstraints = _arcs, PointCurveConstraints = _pointCurves,
            CurvePairConstraints = _curvePairs, PatternPoints = _patterns, ConstraintOrder = _order,
        };

        public ImmutableArray<SketchConstraintRef2d> Original(IEnumerable<SketchConstraintRef2d> addresses) =>
            addresses.Select(address => _stageToFull[address]).ToImmutableArray();

        public ImmutableDictionary<SketchConstraintRef2d, Vector2d>? ToStage(ImmutableDictionary<SketchConstraintRef2d, Vector2d>? directions)
        {
            if (directions is null)
                return null;
            var result = ImmutableDictionary.CreateBuilder<SketchConstraintRef2d, Vector2d>();
            foreach (var (address, direction) in directions)
                if (_fullToStage.TryGetValue(address, out var staged))
                    result.Add(staged, direction);
            return result.ToImmutable();
        }

        public ImmutableDictionary<SketchConstraintRef2d, Vector2d> ToOriginal(ImmutableDictionary<SketchConstraintRef2d, Vector2d> directions) =>
            directions.ToImmutableDictionary(entry => _stageToFull[entry.Key], entry => entry.Value);
    }

    private sealed class OffsetOperands(SketchSegment2d[] segments, SketchCircle2d[] circles, SketchArc2d[] arcs,
        SketchConic2d[] conics, SketchEllipse2d[] ellipses, SketchControlSpline2d[] controlSplines, SketchFitSpline2d[] fitSplines,
        OffsetGeometry geometry)
    {
        public bool Segment(int index) => Curve(new(SketchCurveKind2d.Segment, index));
        public bool Circle(int index) => Curve(new(SketchCurveKind2d.Circle, index));
        public bool Arc(int index) => Curve(new(SketchCurveKind2d.Arc, index));

        public bool CircleConstraintIsHeld(CircleConstraint2d relation, OffsetHolds holds) => relation.Kind switch
        {
            CircleConstraintKind.Radius or CircleConstraintKind.Diameter => HoldsRadius(relation.First, holds),
            CircleConstraintKind.EqualRadius => HoldsRadius(relation.First, holds) && HoldsRadius(relation.Second, holds),
            CircleConstraintKind.Concentric => HoldsCenter(relation.First, holds) && HoldsCenter(relation.Second, holds),
            _ => false,
        };

        public bool IsHeld(SketchCurveRef2d curve, OffsetHolds holds) => curve.Kind switch
        {
            SketchCurveKind2d.Segment when (uint)curve.Index < (uint)segments.Length =>
                PointIsHeld(segments[curve.Index].Start, holds) && PointIsHeld(segments[curve.Index].End, holds),
            SketchCurveKind2d.Circle => HoldsCenter(curve.Index, holds) && HoldsRadius(curve.Index, holds),
            SketchCurveKind2d.Arc when (uint)curve.Index < (uint)arcs.Length =>
                PointIsHeld(arcs[curve.Index].Center, holds) && PointIsHeld(arcs[curve.Index].Start, holds) &&
                PointIsHeld(arcs[curve.Index].End, holds),
            SketchCurveKind2d.Conic when (uint)curve.Index < (uint)conics.Length =>
                PointIsHeld(conics[curve.Index].Start, holds) && PointIsHeld(conics[curve.Index].Apex, holds) &&
                PointIsHeld(conics[curve.Index].End, holds),
            SketchCurveKind2d.Ellipse when (uint)curve.Index < (uint)ellipses.Length => ellipses[curve.Index].IsFixed &&
                PointIsHeld(ellipses[curve.Index].Center, holds) && PointIsHeld(ellipses[curve.Index].MajorAxisEnd, holds),
            SketchCurveKind2d.ControlSpline when (uint)curve.Index < (uint)controlSplines.Length =>
                AllHeld(controlSplines[curve.Index].Points, holds),
            SketchCurveKind2d.FitSpline when (uint)curve.Index < (uint)fitSplines.Length =>
                AllHeld(fitSplines[curve.Index].Points, holds) && AllHeld(fitSplines[curve.Index].TangentHandles, holds),
            _ => false,
        };

        private static bool PointIsHeld(int point, OffsetHolds holds) => (uint)point < (uint)holds.Points.Length && holds.Points[point];
        private bool HoldsCenter(int circle, OffsetHolds holds) => (uint)circle < (uint)circles.Length && PointIsHeld(circles[circle].Center, holds);
        private static bool HoldsRadius(int circle, OffsetHolds holds) => (uint)circle < (uint)holds.Radii.Length && holds.Radii[circle];
        private static bool AllHeld(ImmutableArray<int> points, OffsetHolds holds)
        {
            foreach (var point in points.AsSpan())
                if (!PointIsHeld(point, holds))
                    return false;
            return true;
        }

        public bool Curve(SketchCurveRef2d curve)
        {
            if (geometry.OwnsCurve(curve))
                return true;
            return curve.Kind switch
            {
                SketchCurveKind2d.Segment when (uint)curve.Index < (uint)segments.Length =>
                    geometry.OwnsPoint(segments[curve.Index].Start) || geometry.OwnsPoint(segments[curve.Index].End),
                SketchCurveKind2d.Circle when (uint)curve.Index < (uint)circles.Length => geometry.OwnsPoint(circles[curve.Index].Center),
                SketchCurveKind2d.Arc when (uint)curve.Index < (uint)arcs.Length =>
                    geometry.OwnsPoint(arcs[curve.Index].Center) || geometry.OwnsPoint(arcs[curve.Index].Start) || geometry.OwnsPoint(arcs[curve.Index].End),
                SketchCurveKind2d.Conic when (uint)curve.Index < (uint)conics.Length =>
                    geometry.OwnsPoint(conics[curve.Index].Start) || geometry.OwnsPoint(conics[curve.Index].Apex) ||
                    geometry.OwnsPoint(conics[curve.Index].End),
                SketchCurveKind2d.Ellipse when (uint)curve.Index < (uint)ellipses.Length =>
                    geometry.OwnsPoint(ellipses[curve.Index].Center) || geometry.OwnsPoint(ellipses[curve.Index].MajorAxisEnd),
                SketchCurveKind2d.ControlSpline when (uint)curve.Index < (uint)controlSplines.Length =>
                    ReadsOutput(controlSplines[curve.Index].Points),
                SketchCurveKind2d.FitSpline when (uint)curve.Index < (uint)fitSplines.Length =>
                    ReadsOutput(fitSplines[curve.Index].Points) || ReadsOutput(fitSplines[curve.Index].TangentHandles),
                _ => false,
            };
        }

        private bool ReadsOutput(ImmutableArray<int> points) => !points.IsDefaultOrEmpty && points.Any(geometry.OwnsPoint);
    }
}
