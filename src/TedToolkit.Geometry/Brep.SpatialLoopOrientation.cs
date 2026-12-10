// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts loop_orientation_3d in topology/face/p3.rs and check_seam_crossing in topology/face/p2.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed class SpatialLoopOrientation
    {
        private const int SampleBudget = 65536;
        private const int MaxDepth = 20;
        private readonly Brep _body;
        private readonly BrepFace _face;
        private readonly BrepLoop _loop;
        private readonly Bounds2d _domain;
        private readonly SurfaceProjector _projector;
        private readonly double _periodU;
        private readonly double _periodV;
        private readonly CancellationToken _cancellationToken;
        private int _samples;
        private double _angleDegrees;
        private double _distanceTolerance;
        private Point2d _origin;
        private Bounds2d _bounds;
        private CompensatedSum _area;
        private CompensatedSum _error;

        internal SpatialLoopOrientation(Brep body, BrepFace face, BrepLoop loop, CancellationToken cancellationToken)
        {
            _body = body;
            _face = face;
            _loop = loop;
            _domain = face.Surface.ActiveSurfaceBounds;
            _projector = new((ISurface3d?)face.Plane ?? face.Surface);
            var (closedU, closedV) = SplineClosure.GetClosedAxes(face.Surface);
            _periodU = closedU ? _domain.Width : 0;
            _periodV = closedV ? _domain.Height : 0;
            _cancellationToken = cancellationToken;
        }

        internal BrepLoopOrientation Read(out Bounds2d bounds)
        {
            bounds = default;
            if (_loop.Edges.IsEmpty || _loop.Edges.Length != _loop.TrimCount ||
                !(_domain.Width > 0 && double.IsFinite(_domain.Width) && _domain.Height > 0 && double.IsFinite(_domain.Height)))
                return BrepLoopOrientation.Undetermined;
            for (_angleDegrees = 10; _angleDegrees >= .1; _angleDegrees /= 10)
            {
                _cancellationToken.ThrowIfCancellationRequested();
                _area = default;
                _error = default;
                _bounds = default;
                var first = default(ProjectedSample);
                ProjectedSample? previous = null;
                foreach (var use in _loop.Edges)
                {
                    var edge = _body.GetEdge(use.Edge);
                    if (!(edge.Interval.Length > 0))
                        return BrepLoopOrientation.Undetermined;
                    _distanceTolerance = Math.Max(Math.Max(_body.Tolerance, edge.Tolerance),
                        64 * (double.BitIncrement(1d) - 1) * Math.Max(1, _face.Surface.ControlPoints[0].MaximumMagnitude));
                    CurveTessellationSample[] points;
                    try
                    {
                        points = edge.Curve.Tessellate(new(AngleRadians: _angleDegrees * Math.PI / 180,
                            MinimumSegments: 3, SegmentBudget: SampleBudget), edge.Interval);
                    }
                    catch (ArithmeticException)
                    {
                        return BrepLoopOrientation.Undetermined;
                    }
                    if (use.IsReversed)
                        Array.Reverse(points);
                    var start = Project(points[0].Parameter, points[0].Point, previous);
                    if (start is not { } from)
                        return BrepLoopOrientation.Undetermined;
                    Track(from);
                    if (previous is { } endOfPrevious)
                        _area.Add(SignedTriangle(endOfPrevious, from));
                    else
                    {
                        first = from;
                        _origin = from.Uv;
                    }

                    for (var i = 1; i < points.Length; i++)
                    {
                        var end = Project(points[i].Parameter, points[i].Point, from);
                        if (end is not { } to)
                            return BrepLoopOrientation.Undetermined;
                        if (from.Parameter == to.Parameter)
                        {
                            Track(to);
                            _area.Add(SignedTriangle(from, to));
                        }
                        else if (!Refine(edge.Curve, from, ref to, 0))
                            return BrepLoopOrientation.Undetermined;
                        from = to;
                    }
                    previous = from;
                }

                bounds = _bounds;
                var last = previous!.Value;
                if (_periodU > 0 && Math.Abs(last.Uv.X - first.Uv.X) > .5 * _periodU ||
                    _periodV > 0 && Math.Abs(last.Uv.Y - first.Uv.Y) > .5 * _periodV)
                    return BrepLoopOrientation.Undetermined;
                _area.Add(SignedTriangle(last, first));
                var u = _bounds.Width / _domain.Width;
                var v = _bounds.Height / _domain.Height;
                if (u > 1e-12 && v > 1e-12 && Math.Abs(_area.Value) > 8 * _error.Value + 1e-8 * u * v)
                    return _area.Value > 0 ? BrepLoopOrientation.Counterclockwise : BrepLoopOrientation.Clockwise;
            }
            return BrepLoopOrientation.Undetermined;
        }

        private ProjectedSample? Project(double parameter, Point3d point, ProjectedSample? previous)
        {
            _cancellationToken.ThrowIfCancellationRequested();
            if (++_samples > SampleBudget || !_projector.TryProject(point, out var drop, _distanceTolerance, previous?.RawUv))
                return null;
            var result = new ProjectedSample(parameter, drop.Parameters, drop.Parameters);
            return previous is { } near ? Continue(result, near) : result;
        }

        private void Track(ProjectedSample sample) => _bounds = _bounds.Include(sample.Uv);

        private ProjectedSample Continue(ProjectedSample sample, ProjectedSample previous) => sample with
        {
            Uv = PeriodicParameterMath.ContinueAcrossSeams(sample.RawUv, previous.RawUv, previous.Uv, _periodU, _periodV),
        };

        private bool Refine(ICurve3d curve, ProjectedSample start, ref ProjectedSample end, int depth)
        {
            var firstParameter = double.Lerp(start.Parameter, end.Parameter, .25);
            var middleParameter = double.Lerp(start.Parameter, end.Parameter, .5);
            var lastParameter = double.Lerp(start.Parameter, end.Parameter, .75);
            var quarter = Project(firstParameter, curve.Evaluate(firstParameter), start);
            if (quarter is not { } q || Project(middleParameter, curve.Evaluate(middleParameter), q) is not { } m ||
                Project(lastParameter, curve.Evaluate(lastParameter), m) is not { } r)
                return false;
            end = Continue(end, r);

            var chord = Offset(start.Uv, end.Uv);
            var lengthSquared = chord.Dot(chord);
            var deviation = Math.Max(Distance(q), Math.Max(Distance(m), Distance(r)));
            // Use the same support for the derivative scale and the spatial projection.
            // A planar projection can lie beyond its finite spline chart.
            var derivatives = _face.Plane is { } plane
                ? plane.EvaluateWithDerivatives(start.RawUv.X, start.RawUv.Y)
                : _face.Surface.EvaluateWithDerivatives(start.RawUv.X, start.RawUv.Y);
            var speed = Math.Max(derivatives.DerivativeU.Length, derivatives.DerivativeV.Length);
            var uvTolerance = speed > 0 ? _distanceTolerance / speed : 0;
            var flatness = Math.Max(uvTolerance / Math.Min(_domain.Width, _domain.Height), Math.Sqrt(lengthSquared) * _angleDegrees / 360);
            if (deviation > flatness)
            {
                return depth < MaxDepth && firstParameter != start.Parameter && lastParameter != end.Parameter &&
                    Refine(curve, start, ref q, depth + 1) && Refine(curve, q, ref m, depth + 1) &&
                    Refine(curve, m, ref r, depth + 1) && Refine(curve, r, ref end, depth + 1);
            }

            var low = SignedTriangle(start, q) + SignedTriangle(q, m);
            var high = SignedTriangle(m, r) + SignedTriangle(r, end);
            var startMid = SignedTriangle(start, m);
            var midEnd = SignedTriangle(m, end);
            _error.Add(Math.Abs(low - startMid) + Math.Abs(startMid + midEnd - SignedTriangle(start, end)) + Math.Abs(high - midEnd));
            _area.Add(low + high);
            Track(q);
            Track(m);
            Track(r);
            Track(end);
            return true;

            double Distance(ProjectedSample sample)
            {
                var offset = Offset(start.Uv, sample.Uv);
                var fraction = lengthSquared > 0 ? Math.Clamp(chord.Dot(offset) / lengthSquared, 0, 1) : 0;
                return (offset - chord * fraction).Length;
            }
        }

        private Vector2d Offset(Point2d a, Point2d b) => new((b.X - a.X) / _domain.Width, (b.Y - a.Y) / _domain.Height);

        private double SignedTriangle(ProjectedSample a, ProjectedSample b) => Offset(_origin, a.Uv).Cross(Offset(_origin, b.Uv));

        private readonly record struct ProjectedSample(double Parameter, Point2d RawUv, Point2d Uv);
    }
}
