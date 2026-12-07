namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class TorusRadialSection
    {
        private void AddCoaxialSections()
        {
            var axialSign = Math.Sign(_toRadial.Z.Z);
            var height = _toRadial.Origin.Z;
            var radius = _radial.Radius(height);
            var slope = axialSign * _radial.Slope;
            var offset = Math.Atan2(_toRadial.X.Y, _toRadial.X.X);
            AddSide(1);
            if (_major <= _minor)
                AddSide(-1);

            void AddSide(int sign)
            {
                // Intersect the tube circle with the meridian line of the
                // radial support on the given signed side of the torus.
                var cuts = new List<CircleCut>();
                var reach = _minor * double.Hypot(1, slope);
                var right = radius - sign * _major;
                AddCircularRoots(cuts, right, sign * _minor, -slope * _minor);
                var tangent = Math.Abs(right) >= reach;
                foreach (var cut in SortCircleCuts(cuts))
                {
                    var v = NormalizeSectionAngle(cut.Angle - _phase);
                    if (v > _tube + AngularRoundoff)
                        continue;
                    var (s, c) = PlanarConic.SinCos(cut.Angle);
                    var r = Math.FusedMultiplyAdd(_minor, c, _major);
                    var h = Math.FusedMultiplyAdd(axialSign * _minor, s, height);
                    if (!SectionContains(_radial.Heights, h) || sign * r < -_roundoff)
                        continue;
                    if (Math.Abs(r) <= _roundoff)
                    {
                        AddContact(0, v);
                        continue;
                    }
                    AddAlignedCircle(v, _radial.Heights.Clamp(h), axialSign, offset + (sign < 0 ? Math.PI : 0), tangent, true);
                }
            }
        }

        private void AddAlignedCircle(double fixedAngle, double height, int sign, double offset, bool tangent, bool varySweep)
        {
            var width = varySweep ? _sweep : _tube;
            var cuts = new List<CircleCut> { new(0, true), new(NormalizeSectionAngle(-sign * offset), true) };
            if (width < Math.Tau)
                cuts.Add(new(width, false));
            if (_radial.Width < Math.Tau)
                cuts.Add(new(NormalizeSectionAngle(sign * (_radial.Width - offset)), false));
            if (!varySweep)
            {
                foreach (var pole in _poleTubes)
                    if (pole <= width + AngularRoundoff)
                        cuts.Add(new(pole, true));
                if (tangent)
                {
                    // The curved branches of a tangent meridian meet it
                    // where the meridian reaches its two axial extremes.
                    AddJunction(Math.PI / 2);
                    AddJunction(-Math.PI / 2);
                }
            }
            SnapRadialCuts(cuts, width);
            var parts = ClipCircle(UnitSectionCircle, cuts, point =>
            {
                var angle = CircleAngle(UnitSectionCircle, point);
                return angle <= width + AngularRoundoff &&
                    NormalizeSectionAngle(Math.FusedMultiplyAdd(sign, angle, offset)) <= _radial.Width + AngularRoundoff;
            });
            var fixedParameter = Parameter(fixedAngle, !varySweep);
            foreach (var part in parts.Arcs)
            {
                var center = Math.FusedMultiplyAdd(sign, part.Midpoint, offset);
                var shifted = offset + Math.Round((NormalizeSectionAngle(center) - center) / Math.Tau) * Math.Tau;
                var range = new ParameterInterval(Parameter(part.Min, varySweep), Parameter(part.Max, varySweep));
                if (!(range.Length > 0))
                    throw new ArithmeticException("A torus latitude collapses in its chart.");
                var leader = varySweep ? _torus.Spline.CreateIsoCurveAtV(fixedParameter, range) :
                    _torus.Spline.CreateIsoCurveAtU(fixedParameter, range);
                var breaks = new List<double> { range.Min };
                var points = new List<Point3d> { new(_radial.ToU(Math.FusedMultiplyAdd(sign, part.Min, shifted)), height, 0) };
                var weights = new List<double> { 1 };
                var bound = 0d;
                foreach (var end in RadialChartSpanEnds(part, sign, shifted))
                {
                    var a = breaks[^1];
                    var b = Parameter(end, varySweep);
                    if (b <= a)
                        continue;
                    var c = points[^1].X;
                    var d = _radial.ToU(Math.FusedMultiplyAdd(sign, end, shifted));
                    var w0 = weights[^1];
                    var w1 = w0 * AngularWeightRatio(a, b, c, d, sign, shifted);
                    var span = leader.Extract(new(a, b));
                    var emit = span.ControlPoints.ToArray();
                    var lift = RadialHomogeneousLift(_radial, c, d, w0, w1, height, emit[0]);
                    bound = Math.Max(bound, BoundRadialResidual(lift, emit, span.Weights.ToArray(), emit[0]));
                    points.Add(new(d, height, 0));
                    weights.Add(w1);
                    breaks.Add(b);
                }
                RequireLift(bound);
                var first = new BSplineCurve(1, [Coordinates(range.Min), Coordinates(range.Max)],
                    [range.Min, range.Min, range.Max, range.Max]);
                var second = new BSplineCurve(1, points.ToArray(), ClampedKnots(breaks, 1), weights.ToArray());
                _curves.Add(new(leader, first, second, bound, tangent));
            }
            foreach (var point in parts.Points)
            {
                var angle = CircleAngle(UnitSectionCircle, point);
                AddContact(varySweep ? angle : fixedAngle, varySweep ? fixedAngle : angle);
            }

            Point3d Coordinates(double parameter) => varySweep ? new(parameter, fixedParameter, 0) : new(fixedParameter, parameter, 0);

            void AddJunction(double tubeAngle)
            {
                var angle = NormalizeSectionAngle(tubeAngle - _phase);
                if (angle <= width + AngularRoundoff)
                    cuts.Add(new(angle, true));
            }
        }
    }
}
