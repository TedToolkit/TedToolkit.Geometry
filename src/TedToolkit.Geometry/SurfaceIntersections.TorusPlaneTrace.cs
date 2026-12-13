// Adapts the bounded general intersection contract of SolidCore's surface/surface/p2.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class TorusPlaneSection
    {
        private void AddGeneralSections(double transverse)
        {
            List<CircleCut> negative = [new(0, true), new(_sweep, true)];
            List<CircleCut> positive = [new(0, true), new(_sweep, true)];
            for (var quarter = Math.PI / 2; quarter < _sweep; quarter += Math.PI / 2)
                AddBoth(quarter, false);
            AddTubeCuts(0, true);
            AddTubeCuts(_tube, true);
            for (var quarter = Math.PI / 2; quarter < _tube; quarter += Math.PI / 2)
                AddTubeCuts(quarter, false);

            // At a sweep turn the two tube solutions coincide. The discriminant
            // is quadratic in the transverse plane normal dotted with the radial axis.
            var scale = Math.Max(_major, _minor);
            var big = _major / scale;
            var small = _minor / scale;
            var roots = new List<CircleCut>();
            if (_normal.Z == 0)
            {
                // The axial discriminant factors at the signed extremal radii. Use the same
                // circular equation as a cut at that tube boundary, including its rounding.
                var inner = _major - _minor;
                if (inner != 0)
                    AddCircularRoots(roots, _offset / inner, _normal.X, _normal.Y);
                var outer = _major + _minor;
                var outerProjection = double.IsFinite(outer) ? _offset / outer : (_offset / scale) / (big + small);
                AddCircularRoots(roots, outerProjection, _normal.X, _normal.Y);
            }
            else
            {
                var d = _offset / scale;
                var z = small * _normal.Z;
                var a = (small - big) * (small + big) * transverse * transverse;
                Span<double> critical = stackalloc double[8];
                var count = PolynomialRoots.IsolateBounded([(z - d) * (z + d), 2 * d * big * transverse, a], -1, 1, critical);
                foreach (var root in critical[..count])
                    AddCircularRoots(roots, root * transverse, _normal.X, _normal.Y);
            }
            foreach (var root in roots)
                AddBoth(root.Angle, true);

            var (lo, hi) = (_planeDomain.Min, _planeDomain.Max);
            AddPlaneEdgeCuts(lo, new(hi.X, lo.Y));
            AddPlaneEdgeCuts(new(lo.X, hi.Y), hi);
            AddPlaneEdgeCuts(lo, new(lo.X, hi.Y));
            AddPlaneEdgeCuts(new(hi.X, lo.Y), hi);
            TraceBranch(-1, SortCircleCuts(negative));
            TraceBranch(1, SortCircleCuts(positive));

            var pointRoundoff = Math.Min(_tolerance / 16, 32 * AngularRoundoff * scale);
            for (var i = _points.Count - 1; i >= 0; i--)
            {
                var point = _points[i].Point;
                if (_points.Take(i).Any(previous => previous.Point.OffsetFrom(point).Length <= pointRoundoff) ||
                    _curves.Any(curve => curve.Curve.ControlPoints[0].OffsetFrom(point).Length <= pointRoundoff ||
                        curve.Curve.ControlPoints[^1].OffsetFrom(point).Length <= pointRoundoff))
                    _points.RemoveAt(i);
            }

            void AddBoth(double angle, bool split)
            {
                AddCut(negative, angle, split);
                AddCut(positive, angle, split);
            }

            void AddCut(List<CircleCut> cuts, double angle, bool split)
            {
                if (angle <= _sweep + AngularRoundoff)
                    cuts.Add(new(Math.Abs(angle - _sweep) <= AngularRoundoff ? _sweep : angle, split));
            }

            void AddTubeCuts(double tube, bool split)
            {
                var (sin, cos) = PlanarConic.SinCos(tube + _phase);
                var radius = Math.FusedMultiplyAdd(_minor, cos, _major);
                if (radius == 0)
                    return;
                var tubeRoots = new List<CircleCut>();
                var axial = _minor * sin;
                AddCircularRoots(tubeRoots, Math.FusedMultiplyAdd(-_normal.Z, axial, _offset) / radius, _normal.X, _normal.Y);
                foreach (var crossing in tubeRoots)
                    AddKnownBranch(crossing.Angle, sin, cos, split);
            }

            void AddKnownBranch(double sweep, double sin, double cos, bool split)
            {
                var radial = TransverseNormal(sweep);
                var side = Math.FusedMultiplyAdd(radial, sin, -_normal.Z * cos);
                var rounding = AngularRoundoff * double.Hypot(radial, _normal.Z);
                if (side <= rounding)
                    AddCut(negative, sweep, split);
                if (side >= -rounding)
                    AddCut(positive, sweep, split);
            }

            void AddPlaneEdgeCuts(Point2d first, Point2d last)
            {
                var start = _frame.ToLocal(_plane.Evaluate(first.X, first.Y));
                var end = _frame.ToLocal(_plane.Evaluate(last.X, last.Y));
                var delta = end.OffsetFrom(start);
                if (!delta.IsFinite)
                    throw new ArithmeticException("A plane edge is outside the finite range.");
                var radialBound = _major + _minor;
                var radialBox = new ParameterInterval(-radialBound, radialBound);
                var heightBox = new ParameterInterval(-_minor, _minor);
                var from = 0d;
                var to = 1d;
                if (!ClipSegmentAxis(radialBox, start.X, delta.X, ref from, ref to) ||
                    !ClipSegmentAxis(radialBox, start.Y, delta.Y, ref from, ref to) ||
                    !ClipSegmentAxis(heightBox, start.Z, delta.Z, ref from, ref to))
                    return;

                var midpoint = start.Along(delta, from + (to - from) / 2);
                var p = new Vector3d(midpoint.X / scale, midpoint.Y / scale, midpoint.Z / scale);
                if (from == to)
                {
                    Register(p, 1);
                    if (_major <= _minor)
                        Register(p, -1);
                    return;
                }
                var step = delta.Scale((to - from) / 2).Divide(scale);
                var rr = 4 * big * big;
                var q0 = p.Dot(p) + (big - small) * (big + small);
                var q1 = 2 * p.Dot(step);
                var q2 = step.Dot(step);
                var xy0 = double.Hypot(p.X, p.Y);
                var xy1 = p.X * step.X + p.Y * step.Y;
                var xy2 = step.X * step.X + step.Y * step.Y;
                Span<double> coefficients =
                [
                    (q0 - 2 * big * xy0) * (q0 + 2 * big * xy0),
                    Math.FusedMultiplyAdd(2 * q0, q1, -2 * rr * xy1),
                    Math.FusedMultiplyAdd(q1, q1, Math.FusedMultiplyAdd(2 * q0, q2, -rr * xy2)),
                    2 * q1 * q2,
                    q2 * q2,
                ];
                Span<double> values = stackalloc double[8];
                var intersections = PolynomialRoots.IsolateBounded(coefficients, -1, 1, values);
                foreach (var value in values[..intersections])
                {
                    var point = p.Add(step.Scale(value));
                    Register(point, 1);
                    if (_major <= _minor)
                        Register(point, -1);
                }

                void Register(Vector3d point, int sign)
                {
                    var radius = double.Hypot(point.X, point.Y);
                    if (radius <= AngularRoundoff)
                        return;
                    var signed = sign * radius;
                    var cos = (signed - big) / small;
                    var sin = point.Z / small;
                    if (Math.Abs(double.Hypot(cos, sin) - 1) > 128 * AngularRoundoff)
                        return;
                    AddKnownBranch(WrapTorusAngle(Math.Atan2(sign * point.Y, sign * point.X)), sin, cos, false);
                }
            }
        }

        private void TraceBranch(int branch, CircleCut[] cuts)
        {
            TorusSplineTrace? trace = null;
            var previousInside = false;
            for (var i = 0; i < cuts.Length; i++)
            {
                var first = cuts[i].Angle;
                var last = i + 1 < cuts.Length ? cuts[i + 1].Angle : first;
                if (cuts[i].SplitsChart && trace is not null)
                {
                    CommitTrace(trace);
                    trace = null;
                }
                var middleTube = 0d;
                var middle = first + (last - first) / 2;
                var inside = last > first && TryReadInside(middle, branch, out middleTube);
                var collapsed = inside && _major <= _minor && IsCollapsed(middleTube) &&
                    TryTube(first, branch, out var startTube) && IsCollapsed(startTube) &&
                    TryTube(last, branch, out var endTube) && IsCollapsed(endTube);
                if (collapsed)
                {
                    AddPoint(new(ToParameter(middle, true), ToParameter(middleTube, false)));
                    inside = false;
                }
                if (inside)
                {
                    trace ??= new();
                    FitTraceSpan(trace, first, last, middleTube, branch);
                }
                else
                {
                    if (trace is not null)
                    {
                        CommitTrace(trace);
                        trace = null;
                    }
                    if (!previousInside && TryReadInside(first, branch, out var v))
                        AddPoint(new(ToParameter(first, true), ToParameter(v, false)));
                }
                previousInside = inside;
            }

            bool IsCollapsed(double tube) =>
                Math.Abs(Math.FusedMultiplyAdd(_minor, Math.Cos(tube + _phase), _major))
                    <= Math.Min(_tolerance / 64, 8 * AngularRoundoff * _minor);
        }

        private bool TryReadInside(double sweep, int branch, out double tube)
        {
            if (!TryTube(sweep, branch, out tube))
                return false;
            tube = WrapTorusAngle(tube);
            if (tube > _tube + AngularRoundoff)
                return false;
            var point = _chart.Spline.Evaluate(ToParameter(sweep, true), ToParameter(tube, false));
            var plane = ProjectToPlane(_plane, point);
            return SectionContains(_planeDomain.U, plane.X) && SectionContains(_planeDomain.V, plane.Y);
        }

        private bool TryTube(double sweep, int branch, out double tube)
        {
            tube = default;
            var radial = TransverseNormal(sweep);
            var amplitude = _minor * double.Hypot(radial, _normal.Z);
            var right = Math.FusedMultiplyAdd(-_major, radial, _offset);
            var absolute = Math.Abs(right);
            if (!(amplitude > 0) ||
                absolute - amplitude > AngularRoundoff * (absolute + amplitude + Math.Abs(_offset) + Math.Abs(_major * radial)))
                return false;
            var reach = absolute < amplitude ? CircularLineIntersection.HalfChordLength(amplitude, absolute) : 0;
            tube = Math.Atan2(_normal.Z, radial) + branch * Math.Atan2(reach, right) - _phase;
            return true;
        }

        private double TransverseNormal(double angle)
        {
            var (sin, cos) = PlanarConic.SinCos(angle);
            return Math.FusedMultiplyAdd(_normal.X, cos, _normal.Y * sin);
        }
    }
}
