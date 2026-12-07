// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the complete finite certificate in solidcore/src/curve/curve/projected_pair_ellipse.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

public static partial class CertifiedProjectedCurveMaxima
{
    private sealed partial class EllipseMaximumSearch
    {
        private const int MaximumCells = 4096;
        private const int RootDepth = 48;
        private const int NewtonSteps = 64;

        private readonly CornerQuery _query;
        private readonly Vector _center;
        private readonly Vector _cosineAxis;
        private readonly Vector _sineAxis;
        private readonly EllipseJet _authoredEnd;
        private readonly double _sweep;
        private readonly Interval _diameterSquared;
        private int _visited;

        internal EllipseMaximumSearch(EllipticalArc3d arc, CornerQuery query)
        {
            _query = query;
            var ellipse = arc.Ellipse;
            _sweep = arc.SweepRadians;
            if (!(Math.Abs(_sweep) > 0 && Math.Abs(_sweep) < Math.Tau) || ellipse.XRadius == ellipse.YRadius)
                throw Refused("The finite ellipse certificate requires an open noncircular arc.");

            _center = Vector.From(ellipse.Center);
            var x = Vector.From(ellipse.Frame.XAxis) * ellipse.XRadius;
            var y = Vector.From(ellipse.Frame.YAxis) * ellipse.YRadius;
            var (start, end) = arc.EndpointDirections;
            _cosineAxis = x * start.X + y * start.Y;
            _sineAxis = y * start.X - x * start.Y;
            _authoredEnd = Jet(x * end.X + y * end.Y, y * end.X - x * end.Y);
            var a = query.Project(_cosineAxis);
            var b = query.Project(_sineAxis);
            var aa = a.SquaredLength;
            var bb = b.SquaredLength;
            var ab = a.Dot(b);
            var determinant = aa * bb - ab.Square();
            var discriminant = (aa - bb).Square() + 4 * ab.Square();
            if (!(determinant.IsFinite && determinant.Low > 0 && discriminant.IsFinite && discriminant.Low > 0))
                throw Refused("The projected ellipse is degenerate, circular, or unresolved.");
            _diameterSquared = 2 * (aa + bb + Vector.SquareRoot(discriminant));
        }

        internal CurvePairMaximum[] Run()
        {
            var a = _query.FirstRange;
            var b = _query.SecondRange;
            var maxima = new List<IsolatedMaximum>();
            foreach (var first in new[] { a.Min, a.Max })
            {
                foreach (var second in new[] { b.Min, b.Max })
                {
                    if (first == second)
                        continue;
                    var inwardA = Inward(first, second, first: true, lower: first == a.Min);
                    var inwardB = Inward(first, second, first: false, lower: second == b.Min);
                    if (inwardA.Low > 0 || inwardB.Low > 0)
                        continue;
                    if (StrictInward(inwardA) && StrictInward(inwardB))
                        Add(first, second);
                }
            }

            AddEdge(a.Min, b, first: true, lower: true);
            AddEdge(a.Max, b, first: true, lower: false);
            AddEdge(b.Min, a, first: false, lower: true);
            AddEdge(b.Max, a, first: false, lower: false);

            // Only opposite maxima of the center distance can maximize the pair objective in the interior.
            var rootsA = Isolate(a, _center);
            var rootsB = Isolate(b, _center);
            foreach (var rootA in rootsA)
            {
                var radialA = _query.Project(Read(rootA).Point - _center);
                foreach (var rootB in rootsB)
                {
                    Visit();
                    var alignment = radialA.Dot(_query.Project(Read(rootB).Point - _center));
                    if (alignment.IsFinite && alignment.Low > 0)
                        continue;
                    if (!(alignment.IsFinite && alignment.High < 0))
                        throw Refused("The major-axis roots have unresolved opposite correspondence.");
                    Add(rootA, rootB, oppositeMajorAxis: true);
                }
            }
            if (maxima.Count == 0)
                throw Refused("The clipped ellipse domains have no certified isolated maximum.");
            return _query.RetainCertified(maxima);

            void AddEdge(double fixedParameter, ParameterInterval moving, bool first, bool lower)
            {
                var fixedPoint = Read(fixedParameter).Point;
                foreach (var root in Isolate(moving, fixedPoint))
                {
                    Interval s = first ? fixedParameter : root;
                    Interval t = first ? root : fixedParameter;
                    if (StrictInward(Inward(s, t, first, lower)))
                        Add(s, t);
                }
            }

            void Add(Interval first, Interval second, bool oppositeMajorAxis = false)
            {
                if (maxima.Count == MaximumCells)
                    throw Refused("The ellipse maximum candidate budget was exhausted.");
                maxima.Add(CreateCandidate(first, second, oppositeMajorAxis));
            }
        }

        private Interval Inward(Interval a, Interval b, bool first, bool lower)
        {
            var left = Read(a);
            var right = Read(b);
            var delta = _query.Project(left.Point - right.Point);
            var direction = _query.Project(first ? left.Derivative : right.Derivative);
            return delta.Dot(direction) * (first == lower ? 1 : -1);
        }

        private static bool StrictInward(Interval value)
        {
            if (value.IsFinite && value.High < 0)
                return true;
            if (value.IsFinite && value.Low > 0)
                return false;
            throw Refused("An inward derivative does not isolate a constrained ellipse maximum.");
        }

        private List<Interval> Isolate(ParameterInterval domain, Vector fixedPoint)
        {
            var pending = new Stack<(Interval Range, int Depth)>();
            var roots = new List<Interval>();
            pending.Push((new(domain.Min, domain.Max), 0));
            while (pending.TryPop(out var cell))
            {
                Visit();
                var range = cell.Range;
                var (value, derivative) = EdgeJet(range, fixedPoint);
                if (value.Low > 0 || value.High < 0 || derivative.Low > 0)
                    continue;
                if (derivative.High < 0)
                {
                    var left = EdgeJet(range.Low, fixedPoint).Value;
                    var right = EdgeJet(range.High, fixedPoint).Value;
                    if (left.High < 0 || right.Low > 0)
                        continue;
                    if (left.Low > 0 && right.High < 0)
                    {
                        roots.Add(Contract(range, fixedPoint));
                        continue;
                    }
                }
                if (cell.Depth == RootDepth)
                    throw Refused("An ellipse stationary root or endpoint identity remains unresolved.");
                var middle = SplitParameter(range, fixedPoint);
                if (!(range.Low < middle && middle < range.High))
                    throw Refused("An ellipse stationary root has no representable subdivision.");
                pending.Push((new(middle, range.High), cell.Depth + 1));
                pending.Push((new(range.Low, middle), cell.Depth + 1));
            }
            return roots;
        }

        private double SplitParameter(Interval range, Vector fixedPoint)
        {
            var middle = Vector.Middle(range);
            if (HasSign(middle))
                return middle;
            // Move an artificial split off an isolated root while keeping the two children exhaustive.
            var left = double.Lerp(range.Low, range.High, .375);
            if (left > range.Low && HasSign(left))
                return left;
            var right = double.Lerp(range.Low, range.High, .625);
            return right < range.High && HasSign(right) ? right : middle;

            bool HasSign(double parameter)
            {
                var value = EdgeJet(parameter, fixedPoint).Value;
                return value.Low > 0 || value.High < 0;
            }
        }

        private Interval Contract(Interval range, Vector fixedPoint)
        {
            for (var i = 0; i < NewtonSteps; i++)
            {
                _query.Cancellation.ThrowIfCancellationRequested();
                var middle = Vector.Middle(range);
                var value = EdgeJet(middle, fixedPoint).Value;
                var derivative = EdgeJet(range, fixedPoint).Derivative;
                if (!(derivative.High < 0))
                    throw Refused("The stationary ellipse maximum lost its strict derivative certificate.");
                var next = Intersect(range, (Interval)middle - value / derivative);
                if (next == range)
                    return range;
                range = next;
            }
            return range;
        }

        private (Interval Value, Interval Derivative) EdgeJet(Interval parameter, Vector fixedPoint)
        {
            var jet = Read(parameter);
            var delta = _query.Project(jet.Point - fixedPoint);
            var direction = _query.Project(jet.Derivative);
            var first = delta.Dot(direction);
            var second = direction.SquaredLength + delta.Dot(_query.Project(jet.SecondDerivative));
            if (!(first.IsFinite && second.IsFinite))
                throw Refused("The projected ellipse edge derivative cannot be enclosed.");
            return (first, second);
        }

        private EllipseJet Read(Interval parameter)
        {
            if (!CertifiedCurveSegments.TrySinCos(parameter * _sweep, out var trigonometric))
                trigonometric = (new(-1, 1), new(-1, 1));
            var (sin, cos) = trigonometric;
            var relative = _cosineAxis * cos + _sineAxis * sin;
            var tangent = _sineAxis * cos - _cosineAxis * sin;
            var jet = Jet(relative, tangent);
            return parameter.High == 1
                ? new(Hull(jet.Point, _authoredEnd.Point), Hull(jet.Derivative, _authoredEnd.Derivative),
                    Hull(jet.SecondDerivative, _authoredEnd.SecondDerivative))
                : jet;
        }

        private EllipseJet Jet(Vector relative, Vector tangent) =>
            new(_center + relative, tangent * _sweep, relative * ((Interval)(-_sweep) * _sweep));

        private static Vector Hull(Vector a, Vector b) => new(a.X.Hull(b.X), a.Y.Hull(b.Y), a.Z.Hull(b.Z));

        private void Visit()
        {
            _query.Cancellation.ThrowIfCancellationRequested();
            if (++_visited > MaximumCells)
                throw Refused("The ellipse stationary-root cell budget was exhausted.");
        }

        private readonly record struct EllipseJet(Vector Point, Vector Derivative, Vector SecondDerivative);
    }
}
