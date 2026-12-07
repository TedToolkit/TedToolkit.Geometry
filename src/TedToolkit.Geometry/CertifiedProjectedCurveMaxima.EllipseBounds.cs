// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the root objective bounds in solidcore/src/curve/curve/projected_pair_ellipse.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

public static partial class CertifiedProjectedCurveMaxima
{
    private sealed partial class EllipseMaximumSearch
    {
        private IsolatedMaximum CreateCandidate(Interval a, Interval b, bool oppositeMajorAxis)
        {
            var point = Sample(Vector.Middle(a), Vector.Middle(b));
            if (a.Low == a.High && b.Low == b.High)
                return new(point, point.Enclosure);
            foreach (var s in new[] { a.Low, Vector.Middle(a), a.High })
                foreach (var t in new[] { b.Low, Vector.Middle(b), b.High })
                {
                    var sample = Sample(s, t);
                    if (sample.Enclosure.High > point.Enclosure.High)
                        point = sample;
                }

            var left = Read(a);
            var right = Read(b);
            var projected = _query.Project(left.Point - right.Point);
            var midA = Vector.Middle(a);
            var midB = Vector.Middle(b);
            var middle = _query.Project(Read(midA).Point - Read(midB).Point);
            var moveA = 2 * projected.Dot(_query.Project(left.Derivative)) * (a - midA);
            var moveB = -2 * projected.Dot(_query.Project(right.Derivative)) * (b - midB);
            var metric = Intersect(projected.SquaredLength, GroupedSquaredLength(middle, moveA, moveB));

            // The geometric width of a stationary bracket remains separate from the point's rounding.
            if (a.Low == a.High)
                metric = Intersect(metric, EdgeSquaredDistance(b, left.Point));
            else if (b.Low == b.High)
                metric = Intersect(metric, EdgeSquaredDistance(a, right.Point));
            if (oppositeMajorAxis && a.Low > 0 && a.High < 1 && b.Low > 0 && b.High < 1)
                metric = Intersect(metric, _diameterSquared);
            var objective = Vector.SquareRoot(metric);
            if (!objective.IsFinite)
                throw Refused("The ellipse maximum has no finite objective enclosure.");
            return new(point, objective);
        }

        private Corner Sample(double a, double b) => _query.Evaluate(a, b, Read(a).Point, Read(b).Point);

        private Interval EdgeSquaredDistance(Interval range, Vector fixedPoint)
        {
            var middle = Vector.Middle(range);
            var delta = range - middle;
            var projected = _query.Project(Read(middle).Point - fixedPoint);
            var linear = 2 * EdgeJet(middle, fixedPoint).Value * delta;
            var quadratic = EdgeJet(range, fixedPoint).Derivative * delta.Square();
            return GroupedSquaredLength(projected, linear, quadratic);
        }

        private static Interval GroupedSquaredLength(Vector atMiddle, Interval first, Interval second)
        {
            var direct = (atMiddle.SquaredLength + first) + second;
            Span<Interval> components = stackalloc Interval[3] { atMiddle.X.Square(), atMiddle.Y.Square(), atMiddle.Z.Square() };
            components.Sort(static (a, b) => a.Magnitude.CompareTo(b.Magnitude));
            var grouped = (((components[0] + first) + second) + components[1]) + components[2];
            return Intersect(direct, grouped);
        }

        private static Interval Intersect(Interval first, Interval second)
        {
            var common = new Interval(Math.Max(first.Low, second.Low), Math.Min(first.High, second.High));
            if (!common.IsFinite)
                throw Refused("The ellipse certificate has no finite intersection of its bounds.");
            return common;
        }
    }
}
