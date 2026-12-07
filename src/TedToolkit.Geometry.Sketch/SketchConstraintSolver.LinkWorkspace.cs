using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private static bool[] ReadFixedPoints(SketchSolveResult2d stored, OffsetHolds? holds = null)
    {
        var result = stored.Points.Select(point => point.IsFixed).ToArray();
        foreach (var spline in stored.ControlSplines)
            if (spline.IsFixed)
                foreach (var point in spline.Points)
                    result[point] = true;
        foreach (var spline in stored.FitSplines)
            if (spline.IsFixed)
            {
                foreach (var point in spline.Points)
                    result[point] = true;
                foreach (var handle in spline.TangentHandles.AsSpan())
                    result[handle] = true;
            }
        foreach (var ellipse in stored.Ellipses)
            if (ellipse.IsFixed)
                result[ellipse.Center] = result[ellipse.MajorAxisEnd] = true;
        foreach (var circle in stored.Circles)
            if (circle.IsFixed)
                result[circle.Center] = true;
        foreach (var arc in stored.Arcs)
            if (arc.IsFixed)
                result[arc.Center] = result[arc.Start] = result[arc.End] = true;
        if (holds is not null)
            for (var index = 0; index < result.Length; index++)
                result[index] |= holds.Points[index];
        return result;
    }

    private sealed class LinkRefreshWorkspace
    {
        private readonly SketchSolveResult2d _stored;
        private readonly SketchPoint2d[] _points;
        private readonly SketchCircle2d[] _circles;
        private readonly List<(int Index, Point2d Target)> _pointMoves = [];
        private readonly List<(int Index, double Target)> _radiusMoves = [];
        private readonly List<LinkArcPath> _arcPaths = [];
        private readonly Dictionary<int, Point2d> _arcPoints = [];
        private readonly OffsetHolds? _offsetHolds;

        public LinkRefreshWorkspace(SketchSolveResult2d stored, ReadOnlySpan<SketchLinkedPoint2d> points,
            ReadOnlySpan<SketchLinkedRadius2d> radii, CancellationToken cancellationToken, OffsetHolds? offsetHolds = null)
        {
            _stored = stored;
            _points = stored.Points.ToArray();
            _circles = stored.Circles.ToArray();
            _offsetHolds = offsetHolds;
            FixedPoints = ReadFixedPoints(stored, _offsetHolds);
            var supplied = new Dictionary<int, Point2d>();
            var seen = new HashSet<int>();
            foreach (var point in points)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if ((uint)point.Point >= (uint)_points.Length || (uint)point.State > (uint)SketchLinkState2d.Frozen)
                    throw new ArgumentOutOfRangeException(nameof(points), "The linked point address or state is invalid.");
                if (!FixedPoints[point.Point] || !seen.Add(point.Point))
                    throw new ArgumentException("Each linked point must address a distinct fixed point.", nameof(points));
                if (point.State != SketchLinkState2d.Resolved)
                    continue;

                if (!IsCoordinateValid(point.Position.X) || !IsCoordinateValid(point.Position.Y))
                    throw new ArgumentOutOfRangeException(nameof(points), "The linked point position is outside the sketch range.");
                supplied.Add(point.Point, point.Position);
                var distance = _points[point.Point].Position.DistanceTo(point.Position);
                Span = Math.Max(Span, distance);
                _pointMoves.Add((point.Point, point.Position));
            }

            seen.Clear();
            foreach (var radius in radii)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if ((uint)radius.Circle >= (uint)_circles.Length || (uint)radius.State > (uint)SketchLinkState2d.Frozen)
                    throw new ArgumentOutOfRangeException(nameof(radii), "The linked circle address or state is invalid.");
                if (!IsRadiusHeld(radius.Circle) || !seen.Add(radius.Circle))
                    throw new ArgumentException("Each linked radius must address a distinct fixed circle.", nameof(radii));
                if (radius.State != SketchLinkState2d.Resolved)
                    continue;

                if (!(radius.Radius > ResidualTolerance && radius.Radius <= MaximumCoordinate))
                    throw new ArgumentOutOfRangeException(nameof(radii), "The linked radius is outside the sketch range.");
                var shift = Math.Abs(_circles[radius.Circle].Radius - radius.Radius);
                if (shift == 0)
                    continue;

                Span = Math.Max(Span, shift);
                _radiusMoves.Add((radius.Circle, radius.Radius));
            }

            foreach (var arc in stored.Arcs)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var heldForOffset = _offsetHolds is not null && FixedPoints[arc.Center] && FixedPoints[arc.Start] && FixedPoints[arc.End];
                if ((!arc.IsFixed && !heldForOffset) || !supplied.TryGetValue(arc.Start, out var start) || !supplied.TryGetValue(arc.End, out var end))
                    continue;

                var previousCenter = _points[arc.Center].Position;
                var center = supplied.GetValueOrDefault(arc.Center, previousCenter);
                var from = LinkArcShape.Read(previousCenter, _points[arc.Start].Position, _points[arc.End].Position);
                var to = LinkArcShape.Read(center, start, end);
                if (from.HasValue && to.HasValue && from != to)
                    _arcPaths.Add(new(arc, from.Value, to.Value));
            }
        }

        public bool[] FixedPoints { get; }
        public double Span { get; }

        public SketchSolveResult2d Correct(SketchSolveRequest2d request, SketchSolveResult2d last,
            SketchSolveResult2d? previous, double t, double predictor,
            ImmutableDictionary<SketchConstraintRef2d, Vector2d> directions, bool analyzeRedundancy, CancellationToken cancellationToken)
        {
            last.Points.AsSpan().CopyTo(_points);
            last.Circles.AsSpan().CopyTo(_circles);
            if (previous is not null && predictor > 0)
                Predict(previous, predictor, cancellationToken);

            foreach (var (index, target) in _pointMoves)
                _points[index] = _points[index] with { Position = LinkPointAt(_stored.Points[index].Position, target, t) };
            foreach (var (index, target) in _radiusMoves)
                _circles[index] = _circles[index] with { Radius = LinkValueAt(_stored.Circles[index].Radius, target, t) };
            if (t < 1)
                ApplyArcPaths(t);

            return SolveCore(WithPose(request, _points, _circles, last.Arcs.AsSpan(), last.Ellipses.AsSpan()),
                nameof(SketchSolveRequest2d.PointConstraints),
                cancellationToken, distanceDirections: directions, analyzeRedundancy: analyzeRedundancy, offsetHolds: _offsetHolds)!;
        }

        private void Predict(SketchSolveResult2d previous, double multiplier, CancellationToken cancellationToken)
        {
            for (var index = 0; index < _points.Length; index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (FixedPoints[index])
                    continue;

                var at = _points[index].Position;
                var step = at.OffsetFrom(previous.Points[index].Position) * multiplier;
                var next = new Point2d(at.X + step.X, at.Y + step.Y);
                if (IsCoordinateValid(next.X) && IsCoordinateValid(next.Y))
                    _points[index] = _points[index] with { Position = next };
            }

            for (var index = 0; index < _circles.Length; index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var circle = _circles[index];
                if (IsRadiusHeld(index))
                    continue;

                var radius = circle.Radius + (circle.Radius - previous.Circles[index].Radius) * multiplier;
                if (radius > ResidualTolerance && radius <= MaximumCoordinate)
                    _circles[index] = circle with { Radius = radius };
            }
        }

        private bool IsRadiusHeld(int index) => _circles[index].IsFixed || _offsetHolds?.Radii[index] == true;

        private void ApplyArcPaths(double fraction)
        {
            _arcPoints.Clear();
            foreach (var path in _arcPaths)
            {
                var center = _points[path.Arc.Center].Position;
                var radius = LinkValueAt(path.From.Radius, path.To.Radius, fraction);
                var start = path.From.StartAngle + SketchAngles2d.Wrap(path.To.StartAngle - path.From.StartAngle) * fraction;
                var sweep = LinkValueAt(path.From.Sweep, path.To.Sweep, fraction);
                if (!Supply(path.Arc.Start, At(center, radius, start)) || !Supply(path.Arc.End, At(center, radius, start + sweep)))
                    return;
            }

            foreach (var (point, position) in _arcPoints)
                _points[point] = _points[point] with { Position = position };

            bool Supply(int point, Point2d position)
            {
                if (_arcPoints.TryGetValue(point, out var stored))
                    return stored.DistanceTo(position) <= ResidualTolerance;
                if (!IsCoordinateValid(position.X) || !IsCoordinateValid(position.Y))
                    return false;
                _arcPoints.Add(point, position);
                return true;
            }

            static Point2d At(Point2d center, double radius, double angle)
            {
                var (sin, cos) = Math.SinCos(angle);
                return new(center.X + radius * cos, center.Y + radius * sin);
            }
        }

        private static double LinkValueAt(double from, double to, double fraction) => fraction == 1 ? to : from + (to - from) * fraction;

        private static Point2d LinkPointAt(Point2d from, Point2d to, double fraction) =>
            new(LinkValueAt(from.X, to.X, fraction), LinkValueAt(from.Y, to.Y, fraction));

        private readonly record struct LinkArcPath(SketchArc2d Arc, LinkArcShape From, LinkArcShape To);

        private readonly record struct LinkArcShape(double Radius, double StartAngle, double Sweep)
        {
            public static LinkArcShape? Read(Point2d center, Point2d start, Point2d end)
            {
                var first = start.OffsetFrom(center);
                var second = end.OffsetFrom(center);
                var radius = first.Length;
                return radius > ResidualTolerance && Math.Abs(radius - second.Length) <= ResidualTolerance
                    ? new(radius, Math.Atan2(first.Y, first.X), SketchArc2d.CounterclockwiseSweep(first, second)) : null;
            }
        }
    }
}
