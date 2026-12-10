// Extends the generator/sphere intersection in SolidCore's surface/sphere.rs
// to the bounded off-axis cases of surface/surface/p2.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class OffAxisSphereRadialTrace(
        SphereSectionChart sphere, PairChart radial, Point3d center, double sphereRadius,
        double radiusAtOrigin, double halfAngle, double tolerance, bool regularRetry = false)
    {
        private readonly List<SphereRadialIntersectionArc> _arcs = [];
        private readonly List<SurfaceIntersectionSample> _points = [];
        private readonly List<CircleCut> _turns = [];
        private readonly List<CircleCut> _heights = [];
        private readonly List<SphereBoundaryCut> _sphereBoundaries = [];
        private readonly List<SphereBoundaryCut> _sphereKnots = [];
        private readonly double _offset = double.Hypot(center.X, center.Y);
        private readonly (double Radius, double Height) _generator = Math.SinCos(halfAngle);
        private double _apex = double.NaN;

        private readonly record struct SphereBoundaryCut(CircleCut Cut, int Branch, int Pole = 0);
        private readonly record struct RaySample(double Height, Point3d Point, Vector3d Tangent);

        public SphereRadialIntersection Intersect()
        {
            var lo = radial.Radius(radial.Heights.Min);
            var hi = radial.Radius(radial.Heights.Max);
            var roundoff = RadialRoundoff;
            if (_offset - sphereRadius - Math.Max(lo, hi) > roundoff ||
                Math.Min(lo, hi) - _offset - sphereRadius > roundoff)
                return new(sphere.Form, radial.Form, [], []);

            var end = lo == 0 ? radial.Heights.Min : hi == 0 ? radial.Heights.Max : double.NaN;
            if (double.IsFinite(end) && Math.Abs(double.Hypot(_offset, end - center.Z) - sphereRadius) <= roundoff)
                _apex = end;
            AddTurns();
            AddHeightCut(radial.Heights.Min, lo);
            AddHeightCut(radial.Heights.Max, hi);
            AddSphereCuts();
            AddBranch(-1);
            AddBranch(1);
            if (double.IsFinite(_apex))
                AddContact(0, _apex, radial.Frame.Origin.Along(radial.Frame.ZAxis, _apex));
            var points = _points.Where(point => !_arcs.Any(arc =>
                arc.Curve.ControlPoints[0].OffsetFrom(point.Point).Length <= tolerance ||
                arc.Curve.ControlPoints[^1].OffsetFrom(point.Point).Length <= tolerance)).ToArray();
            return new(sphere.Form, radial.Form, _arcs.ToArray(), points);
        }

        private double RadialRoundoff => AngularRoundoff * Math.Max(sphereRadius,
            Math.Max(_offset, Math.Max(radial.Radius(radial.Heights.Min), radial.Radius(radial.Heights.Max))));

        private double SignedNormalAt(double projectedCenter) =>
            Math.FusedMultiplyAdd(radiusAtOrigin - projectedCenter, _generator.Height, center.Z * _generator.Radius);

        private double StationAt(double projectedCenter) =>
            Math.FusedMultiplyAdd(-_generator.Radius, SignedNormalAt(projectedCenter), center.Z);

        private void AddTurns()
        {
            if (double.IsFinite(_apex))
            {
                var shift = (_apex - StationAt(0)) / (_generator.Radius * _generator.Height);
                AddCircularRoots(_turns, shift, center.X, center.Y, true);
                return;
            }
            var normal = SignedNormalAt(0);
            var scale = Math.Max(Math.Abs(normal), Math.Max(_offset, sphereRadius));
            if (!double.IsFinite(scale))
                throw new ArithmeticException("The sphere's generator distance cannot be represented.");
            var h = normal / scale;
            var rho = _offset / scale;
            var rr = sphereRadius / scale;
            var originDistance = double.Hypot(h, rho);
            Span<double> roots = stackalloc double[2];
            var count = PolynomialRoots.IsolateBounded(
                [(rr - originDistance) * (rr + originDistance), 2 * h * _generator.Height, _generator.Radius * _generator.Radius],
                -rho, rho, roots);
            foreach (var root in roots[..count])
                AddCircularRoots(_turns, root, center.X / scale, center.Y / scale, true);
        }

        private void AddHeightCut(double height, double radius)
        {
            if (!(radius > 0))
                return;
            var axial = Math.Abs(height - center.Z);
            var scale = Math.Max(sphereRadius, Math.Max(radius, Math.Max(axial, _offset)));
            if (!double.IsFinite(scale))
                return;
            var r = radius / scale;
            var delta = double.Hypot(_offset / scale, axial / scale);
            var rr = sphereRadius / scale;
            var target = (r * r + (delta - rr) * (delta + rr)) / (2 * r);
            AddCircularRoots(_heights, target, center.X / scale, center.Y / scale);
        }

        private void AddBranch(int branch)
        {
            var boundaries = new List<CircleCut> { new(0, true) };
            boundaries.AddRange(_turns);
            boundaries.AddRange(_heights);
            foreach (var cut in _sphereBoundaries)
                if (cut.Branch == 0 || cut.Branch == branch)
                    boundaries.Add(cut.Cut);
            if (radial.Width < Math.Tau)
                boundaries.Add(new(radial.Width, false));
            SnapRadialCuts(boundaries, radial.Width);
            var sections = ClipCircle(UnitSectionCircle, boundaries, point =>
            {
                var angle = CircleAngle(UnitSectionCircle, point);
                return angle <= radial.Width + AngularRoundoff && TryRead(angle, branch, out var sample) &&
                    sample.Height != _apex && SectionContains(radial.Heights, sample.Height) && sphere.Contains(sample.Point);
            });
            var knots = new List<CircleCut>();
            for (var quarter = 1; quarter * ConicSplineForm.QuarterTurn < radial.Width; quarter++)
                knots.Add(new(quarter * ConicSplineForm.QuarterTurn, false));
            foreach (var cut in _sphereKnots)
                if (cut.Branch == 0 || cut.Branch == branch)
                    knots.Add(cut.Cut);
            SnapRadialCuts(knots, radial.Width);
            var ordered = SortCircleCuts(knots);
            foreach (var arc in sections.Arcs)
                FitBranch(arc, ordered, branch);
            foreach (var point in sections.Points)
            {
                var angle = CircleAngle(UnitSectionCircle, point);
                if (TryRead(angle, branch, out var sample))
                    AddContact(angle, sample.Height, sample.Point);
            }
        }

        private bool TryRead(double angle, int branch, out RaySample sample)
        {
            var (sin, cos) = Math.SinCos(angle);
            var projected = Math.FusedMultiplyAdd(center.X, cos, center.Y * sin);
            var transverse = Math.FusedMultiplyAdd(-center.X, sin, center.Y * cos);
            var normal = SignedNormalAt(projected);
            var station = Math.FusedMultiplyAdd(-_generator.Radius, normal, center.Z);
            var stationDerivative = _generator.Radius * _generator.Height * transverse;
            double height;
            double heightDerivative;
            if (double.IsFinite(_apex))
            {
                var second = Math.FusedMultiplyAdd(2, station, -_apex);
                var isApex = branch < 0 ? _apex <= second : _apex >= second;
                height = isApex || IsTurn(angle) ? _apex : second;
                heightDerivative = isApex ? 0 : 2 * stationDerivative;
            }
            else
            {
                var distance = double.Hypot(normal, transverse);
                if (distance - sphereRadius > RadialRoundoff)
                {
                    sample = default;
                    return false;
                }
                var reach = distance < sphereRadius && !IsTurn(angle) ?
                    CircularLineIntersection.HalfChordLength(sphereRadius, distance) : 0;
                height = Math.FusedMultiplyAdd(branch * _generator.Height, reach, station);
                heightDerivative = reach > 0 ? stationDerivative + branch * _generator.Height *
                    Math.FusedMultiplyAdd(normal, _generator.Height, projected) * transverse / reach : double.NaN;
            }
            var radius = radial.Radius(height);
            var point = radial.Frame.ToWorld(new Point3d(radius * cos, radius * sin, height));
            var tangent = radial.Frame.ToWorld(new Vector3d(
                radial.Slope * cos * heightDerivative - radius * sin, radial.Slope * sin * heightDerivative + radius * cos, heightDerivative));
            sample = new(height, point, tangent);
            return point.IsFinite;
        }

        private bool IsTurn(double angle) => _turns.Any(turn => NearAngle(angle, turn.Angle));

        private static bool NearAngle(double a, double b) =>
            Math.Abs(Math.IEEERemainder(a - b, Math.Tau)) <= 4 * AngularRoundoff;

        private void AddContact(double angle, double height, Point3d point)
        {
            if (!sphere.Contains(point) || _points.Any(existing => existing.Point.OffsetFrom(point).Length <= tolerance))
                return;
            var a = sphere.Coordinates(point);
            var boundedHeight = radial.Heights.Clamp(height);
            var b = new Point2d(radial.ToU(angle), boundedHeight);
            var model = radial.Form.Spline.Evaluate(b.X, b.Y);
            if (!(BoundRadialPoint(radial, b.X, b.Y, model) <= tolerance &&
                sphere.Form.Spline.Evaluate(a.X, a.Y).OffsetFrom(model).Length <= tolerance))
                throw new ArithmeticException("A sphere and radial contact cannot be lifted within tolerance.");
            _points.Add(new(model, a, b));
        }
    }
}
