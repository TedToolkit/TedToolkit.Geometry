namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class ConePairTrace
    {
        private void AddCommonApexGenerators()
        {
            // A positive nappe cuts the unit sphere through the apex in a
            // small circle. Test that circle against the other nappe's plane.
            var axis = _toFirst.Z.Scale(Math.Sign(second.Slope));
            var length = double.Hypot(1, first.Slope);
            var axial = Math.Sign(first.Slope) / length;
            var radial = Math.Abs(first.Slope) / length;
            var offset = 1 / double.Hypot(1, second.Slope);
            var cuts = new List<CircleCut>();
            AddCircularRoots(cuts, Math.FusedMultiplyAdd(-axial, axis.Z, offset),
                radial * axis.X, radial * axis.Y);
            foreach (var cut in SortCircleCuts(cuts))
                AddGenerator(cut.Angle);
        }

        private void AddApexContacts(double apex, double otherApex)
        {
            if (double.IsFinite(apex) && SectionContains(first.Heights, apex))
            {
                var local = _toSecond.Point(new(0, 0, apex));
                if (OnWall(second, local))
                {
                    var height = first.Heights.Clamp(apex);
                    _firstApexRoot = (height - first.Heights.Min) / first.Heights.Length;
                    AddContact(0, height, local);
                }
            }
            if (!double.IsFinite(otherApex) || !SectionContains(second.Heights, otherApex))
                return;
            var point = _toFirst.Point(new(0, 0, otherApex));
            if (!OnWall(first, point) || !SectionContains(first.Heights, point.Z) || !IsInsideAngle(first, point))
                return;
            var angle = IsTip(point) ? 0 : ChartAngle(point);
            AddContact(angle, point.Z, new(0, 0, otherApex));
            if (!IsTip(point))
            {
                _secondApexAngle = angle;
                _secondApexHeight = otherApex;
                _boundaries.Add(new(angle, true));
            }
        }

        private double CommonGenerator(double secondApex)
        {
            double angle;
            if (second.Slope == 0)
            {
                // A line on a cylinder must be parallel to its axis.
                var direction = _toFirst.Z;
                var signed = first.Slope * direction.Z;
                if (signed == 0)
                    return double.NaN;
                angle = NormalizeSectionAngle(Math.Atan2(direction.Y / signed, direction.X / signed));
            }
            else
            {
                // A line on a conical support passes through the apex of that support.
                var local = _toFirst.Point(new(0, 0, secondApex));
                if (!OnWall(first, local) || IsTip(local))
                    return double.NaN;
                var sign = Math.Sign(first.Radius(local.Z));
                angle = NormalizeSectionAngle(Math.Atan2(sign * local.Y, sign * local.X));
            }
            return OnWall(second, _toSecond.Point(LocalPoint(first, angle, first.Heights.Min))) &&
                OnWall(second, _toSecond.Point(LocalPoint(first, angle, first.Heights.Midpoint))) &&
                OnWall(second, _toSecond.Point(LocalPoint(first, angle, first.Heights.Max))) ? angle : double.NaN;
        }

        private bool OnWall(PairChart chart, Point3d local)
        {
            if (!local.IsFinite)
                return false;
            var radial = double.Hypot(local.X, local.Y);
            var radius = Math.Abs(chart.Radius(local.Z));
            var error = Math.Min(tolerance / 8, Math.Max(roundoff, AngularRoundoff * Math.Max(radial, radius)));
            return Math.Abs(radial - radius) <= error;
        }

        private void AddGenerator(double angle)
        {
            if (angle > first.Width + AngularRoundoff)
                return;
            var start = _toSecond.Point(LocalPoint(first, angle, first.Heights.Min));
            var end = _toSecond.Point(LocalPoint(first, angle, first.Heights.Max));
            var step = end.OffsetFrom(start);
            var t0 = 0d;
            var t1 = 1d;
            if (!ClipSegmentAxis(second.Heights, start.Z, step.Z, ref t0, ref t1))
                return;
            var mid = start.Along(step, t0 + (t1 - t0) / 2);
            if (!IsInsideAngle(second, mid))
                return;
            var min = first.Heights.Evaluate(t0);
            var max = first.Heights.Evaluate(t1);
            if (min == max)
            {
                AddContact(angle, min, mid);
                return;
            }

            var otherAngle = ChartAngle(mid);
            var u = first.ToU(angle);
            var v = second.ToU(otherAngle);
            var b0 = second.Heights.Clamp(Math.FusedMultiplyAdd(t0, step.Z, start.Z));
            var b1 = second.Heights.Clamp(Math.FusedMultiplyAdd(t1, step.Z, start.Z));
            var line = first.Form.Spline.CreateIsoCurveAtU(u, new(min, max));
            if (_curves.Any(curve => curve.Curve.Degree == 1 &&
                curve.Curve.ControlPoints[0].OffsetFrom(line.ControlPoints[0]).Length <= roundoff &&
                curve.Curve.ControlPoints[^1].OffsetFrom(line.ControlPoints[^1]).Length <= roundoff))
                return;
            var p = line.ControlPoints[0];
            var q = line.ControlPoints[^1];
            var bound = Math.Max(Math.Max(BoundRadialPoint(first, u, min, p), BoundRadialPoint(first, u, max, q)),
                Math.Max(BoundRadialPoint(second, v, b0, p), BoundRadialPoint(second, v, b1, q)));
            RequireLift(bound);
            double[] knots = [min, min, max, max];
            var (s0, c0) = Math.SinCos(angle);
            var (s1, c1) = Math.SinCos(otherAngle);
            var normal = new Vector3d(c0, s0, -first.Slope);
            var otherNormal = _toFirst.Direction(new(c1, s1, -second.Slope));
            var tangent = normal.TryNormalizeDirection(out var n0) && otherNormal.TryNormalizeDirection(out var n1) &&
                n0.Cross(n1).Length <= AngularRoundoff;
            _curves.Add(new(line, new(1, [new(u, min, 0), new(u, max, 0)], knots),
                new(1, [new(v, b0, 0), new(v, b1, 0)], knots), bound, tangent));
        }
    }
}
