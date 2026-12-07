// Reduces SolidCore's torus implicit residual in surface/implicit.rs to two bisector planes.
namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed class CenteredTorusSection(TorusSectionChart first, TorusSectionChart second, double tolerance)
    {
        private readonly List<RadialSurfaceIntersectionCurve> _curves = [];
        private readonly List<SurfaceIntersectionSample> _points = [];
        private readonly double _roundoff = Math.Min(tolerance / 16, 64 * AngularRoundoff * Math.Max(first.Major, first.Minor));

        public RadialSurfaceIntersection Intersect()
        {
            TraceBisector(1);
            TraceBisector(-1);
            if (first.Major == first.Minor)
            {
                var a = NormalizeSectionAngle(Math.PI - first.Phase);
                var b = NormalizeSectionAngle(Math.PI - second.Phase);
                if (a <= first.Tube + AngularRoundoff && b <= second.Tube + AngularRoundoff)
                    AddPoint(first.Coordinates(0, a), second.Coordinates(0, b));
            }

            return new(first.Form, second.Form, false, _curves.ToArray(), _points.Where(sample =>
                !_curves.Any(curve => curve.Curve.ControlPoints[0].OffsetFrom(sample.Point).Length <= _roundoff ||
                    curve.Curve.ControlPoints[^1].OffsetFrom(sample.Point).Length <= _roundoff)).ToArray(), []);
        }

        private void TraceBisector(int axisSign)
        {
            // Equal centered implicit tori differ only by their squared axial heights.
            // The resulting plane reflection fixes every section point and maps the two angular charts.
            var n = first.Frame.ZAxis.Subtract(second.Frame.ZAxis.Scale(axisSign));
            if (!n.TryNormalizeDirection(out var normal))
                throw new ArithmeticException("The torus bisector normal cannot be represented.");
            var x = first.Frame.XAxis;
            var reflected = second.Frame.ToLocal(x.Subtract(normal.Scale(2 * x.Dot(normal))));
            var uMap = new AngularMap(first.Sweep, second.Sweep, -axisSign, Math.Atan2(reflected.Y, reflected.X));
            var vMap = new AngularMap(first.Tube, second.Tube, axisSign, axisSign * first.Phase - second.Phase);

            // Compute the axial component as a half chord to avoid loss when the axes nearly agree.
            var axial = n.Length / 2;
            var local = first.Frame.ToLocal(normal);
            var scale = Math.Max(first.Major, first.Minor);
            var major = first.Major / scale;
            var minor = first.Minor / scale;
            var transverse = double.Hypot(local.X, local.Y);
            var radiusGap = (first.Major - first.Minor) / scale;
            var factor = Math.Sqrt(Math.Abs(radiusGap) * (major + minor));
            var axialTerm = minor * axial;
            var limit = radiusGap > 0 ? axialTerm / factor : double.PositiveInfinity;

            var cuts = new List<CircleCut>();
            AddChartEvents(uMap, (angle) => cuts.Add(new(angle, false)));
            AddChartEvents(vMap, angle =>
            {
                var (sin, cos) = PlanarConic.SinCos(first.Phase + angle);
                var radius = Math.FusedMultiplyAdd(minor, cos, major);
                if (radius != 0)
                    AddCircularRoots(cuts, -minor * axial * sin / radius, local.X, local.Y);
            });
            // Split both traces at their common line so the four shared points are endpoints.
            AddCircularRoots(cuts, 0, local.X, local.Y);
            if (limit <= transverse * (1 + AngularRoundoff))
            {
                AddCircularRoots(cuts, -limit, local.X, local.Y, true);
                AddCircularRoots(cuts, limit, local.X, local.Y, true);
            }
            SnapRadialCuts(cuts, first.Sweep);
            if (first.Sweep == Math.Tau)
                cuts.Add(new(Math.Tau, cuts.Any(cut => cut.Angle == 0 && cut.SplitsChart)));
            var events = SortCircleCuts(cuts);
            for (var branch = -1; branch <= 1; branch += 2)
            for (var i = 0; i < events.Length && events[i].Angle <= first.Sweep; i++)
            {
                var start = events[i];
                var end = i + 1 < events.Length ? events[i + 1] : start;
                if (end.Angle > start.Angle && end.Angle <= first.Sweep)
                {
                    var sweep = new ParameterInterval(start.Angle, end.Angle);
                    if (TryTube(sweep.Midpoint, branch, false, out var middle) && Inside(sweep.Midpoint, middle) && !Collapsed(middle))
                    {
                        Fit(sweep, branch, middle, start.SplitsChart, end.SplitsChart);
                    }
                }
                if (TryTube(start.Angle, branch, start.SplitsChart, out var tube) && Inside(start.Angle, tube) && !Collapsed(tube))
                    AddPoint(first.Coordinates(start.Angle, tube), second.Coordinates(uMap.Wrapped(start.Angle), vMap.Wrapped(tube)));
            }

            bool Inside(double u, double v) => v <= first.Tube + AngularRoundoff && uMap.Wrapped(u) <= second.Sweep + AngularRoundoff &&
                vMap.Wrapped(v) <= second.Tube + AngularRoundoff;

            bool Collapsed(double tube) => first.Major == first.Minor &&
                Math.Abs(Math.IEEERemainder(first.Phase + tube - Math.PI, Math.Tau)) <= AngularRoundoff;

            bool TryTube(double u, int branch, bool atTurn, out double tube)
            {
                var (s, c) = PlanarConic.SinCos(u);
                var radial = Math.FusedMultiplyAdd(local.X, c, local.Y * s);
                var right = -major * radial;
                if (Math.Abs(radial) > limit + AngularRoundoff * (limit + transverse))
                {
                    tube = default;
                    return false;
                }

                var transverseTerm = Math.Abs(radial) * factor;
                var chord = atTurn ? 0 : radiusGap > 0 ?
                    CircularLineIntersection.HalfChordLength(axialTerm, Math.Min(transverseTerm, axialTerm)) :
                    double.Hypot(axialTerm, transverseTerm);
                tube = NormalizeSectionAngle(Math.Atan2(axial, radial) + branch * Math.Atan2(chord, right) - first.Phase);
                return true;
            }

            void Fit(ParameterInterval sweep, int branch, double middleTube, bool fromTurn, bool toTurn)
            {
                var uOffset = uMap.UnwrapOffset(sweep);
                var vOffset = vMap.UnwrapOffset(new(middleTube, middleTube));
                var firstPatch = SectionPatch.At(first.Form, first.Coordinates(sweep.Midpoint, middleTube));
                var secondPatch = SectionPatch.At(second.Form, second.Coordinates(uMap.Map(sweep.Midpoint, uOffset), vMap.Map(middleTube, vOffset)));
                var trace = new SectionTraceFit(first.Frame.Origin, tolerance);
                trace.FitPatch(firstPatch, secondPatch, sweep, fraction =>
                {
                    var u = TraceAngle(sweep, fraction, fromTurn, toTurn);
                    if (!TryTube(u, branch, fraction == 0 && fromTurn || fraction == 1 && toTurn, out var angle))
                        throw new ArithmeticException("A centered torus branch does not reach its sweep cut.");
                    var v = angle + Math.Round((middleTube - angle) / Math.Tau) * Math.Tau;
                    return new(firstPatch.Active.Clamp(first.Coordinates(u, v)),
                        secondPatch.Active.Clamp(second.Coordinates(uMap.Map(u, uOffset), vMap.Map(v, vOffset))));
                });
                var result = trace.Build();
                _curves.Add(new(result.Curve, result.First, result.Second,
                    Math.Max(result.FirstBound, result.SecondBound), false));
            }
        }

        private void AddPoint(Point2d a, Point2d b)
        {
            var point = first.Form.Spline.Evaluate(a.X, a.Y);
            if (_points.Any(sample => sample.Point.OffsetFrom(point).Length <= _roundoff))
                return;
            if (second.Form.Spline.Evaluate(b.X, b.Y).OffsetFrom(point).Length > tolerance)
                throw new ArithmeticException("A centered torus contact cannot be lifted within tolerance.");
            _points.Add(new(point, a, b));
        }

        private static void AddChartEvents(AngularMap map, Action<double> add)
        {
            foreach (var angle in ChartAngles(map.Width))
                add(angle);
            foreach (var angle in ChartAngles(map.SecondWidth))
                add(NormalizeSectionAngle(map.Sign * (angle - map.Offset)));

            static IEnumerable<double> ChartAngles(double width)
            {
                yield return 0;
                for (var angle = Math.PI / 2; angle < width; angle += Math.PI / 2)
                    yield return angle;
                yield return width;
            }
        }
    }
}
