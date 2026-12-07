namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class ConePairTrace(PairChart first, PairChart second, double tolerance, double roundoff)
    {
        private readonly RadialFrameMap _toSecond = new(first.Frame, second.Frame);
        private readonly RadialFrameMap _toFirst = new(second.Frame, first.Frame);
        private readonly List<RadialSurfaceIntersectionCurve> _curves = [];
        private readonly List<SurfaceIntersectionSample> _points = [];
        private readonly List<CircleCut> _boundaries = [new(0, true)];
        private readonly List<CircleCut> _knots = [];
        private readonly List<double> _turns = [];
        private readonly ConeRayFamily _rays = new(first, second, new(first.Frame, second.Frame));
        private double _firstApexRoot = double.NaN;
        private double _secondApexAngle = double.NaN;
        private double _secondApexHeight = double.NaN;

        private readonly record struct ConeSample(double Height, Point3d Other);

        public RadialSurfaceIntersection Intersect()
        {
            var apex = ApexHeight(first);
            var otherApex = ApexHeight(second);
            var hasFirstApex = double.IsFinite(apex);
            var hasSecondApex = double.IsFinite(otherApex);
            var sameApex = hasFirstApex && hasSecondApex &&
                _toSecond.Point(new(0, 0, apex)).OffsetFrom(new(0, 0, otherApex)).Length <= roundoff;
            AddApexContacts(apex, otherApex);
            if (sameApex)
            {
                AddCommonApexGenerators();
                return Result();
            }
            var linear = _rays.LinearAngles();
            var shared = CommonGenerator(otherApex);
            if (double.IsFinite(shared))
            {
                _rays.FactorGenerator(shared);
                _boundaries.Add(new(shared, true));
                AddGenerator(shared);
            }

            var turns = double.IsFinite(_firstApexRoot) ? _rays.ApexTurnAngles(_firstApexRoot) : _rays.TurnAngles();
            if (double.IsFinite(_secondApexAngle))
                turns.Add(_secondApexAngle);
            _turns.AddRange(SortedAngles(turns));
            foreach (var angle in _turns)
                _boundaries.Add(new(angle, true));
            foreach (var angle in SortedAngles(linear))
                _boundaries.Add(new(angle, true));
            AddDomainCuts();
            SnapRadialCuts(_boundaries, first.Width);
            SnapRadialCuts(_knots, first.Width);
            var knots = SortCircleCuts(_knots);
            Trace(-1, knots);
            Trace(1, knots);
            return Result();
        }

        private RadialSurfaceIntersection Result()
        {
            var points = _points.Where(point => !_curves.Any(curve =>
                curve.Curve.ControlPoints[0].OffsetFrom(point.Point).Length <= tolerance ||
                curve.Curve.ControlPoints[^1].OffsetFrom(point.Point).Length <= tolerance)).ToArray();
            return new(first.Form, second.Form, false, _curves.ToArray(), points, []);
        }

        private void Trace(int branch, CircleCut[] knots)
        {
            var sections = ClipCircle(UnitSectionCircle, _boundaries, unit =>
            {
                var angle = CircleAngle(UnitSectionCircle, unit);
                return angle <= first.Width + AngularRoundoff && TrySample(angle, branch, out var sample) &&
                    SectionContains(first.Heights, sample.Height) && SectionContains(second.Heights, sample.Other.Z) &&
                    IsInsideAngle(second, sample.Other);
            });
            foreach (var arc in sections.Arcs)
                FitArc(arc, knots, branch);
            foreach (var point in sections.Points)
            {
                var angle = CircleAngle(UnitSectionCircle, point);
                if (TrySample(angle, branch, out var sample))
                    AddContact(angle, sample.Height, sample.Other);
            }
        }

        private bool TrySample(double angle, int branch, out ConeSample sample, bool includeApex = false)
        {
            sample = default;
            if (!_rays.TryRoot(angle, branch, IsTurn(angle), _firstApexRoot, out var fraction) ||
                fraction == _firstApexRoot && !includeApex)
                return false;
            var height = first.Heights.Evaluate(fraction);
            var other = _toSecond.Point(LocalPoint(first, angle, height));
            if (!other.IsFinite || !double.IsFinite(height))
                return false;
            sample = new(height, other);
            return true;
        }

        private bool IsTurn(double angle) => _turns.Any(turn => SameConeAngle(turn, angle));

        private bool IsInsideAngle(PairChart chart, Point3d point) =>
            IsTip(point) || ChartAngle(point) <= chart.Width + AngularRoundoff;

        private bool IsTip(Point3d point) => double.Hypot(point.X, point.Y) <= roundoff;

        private static Point3d LocalPoint(PairChart chart, double angle, double height)
        {
            var (sin, cos) = Math.SinCos(angle);
            var radius = chart.Radius(height);
            return new(radius * cos, radius * sin, height);
        }

        private static Vector3d LocalGenerator(PairChart chart, double angle)
        {
            var (sin, cos) = Math.SinCos(angle);
            return new(chart.Slope * cos, chart.Slope * sin, 1);
        }

        private static double ChartAngle(Point3d point) => NormalizeSectionAngle(Math.Atan2(point.Y, point.X));

        private static IEnumerable<double> SortedAngles(List<double> angles) =>
            SortCircleCuts(angles.Select(angle => new CircleCut(NormalizeSectionAngle(angle), false)).ToList())
                .Select(cut => cut.Angle);

        private void AddContact(double angle, double height, Point3d other)
        {
            if (!SectionContains(first.Heights, height) || !SectionContains(second.Heights, other.Z) ||
                !IsInsideAngle(second, other))
                return;
            var firstUv = new Point2d(first.ToU(angle), first.Heights.Clamp(height));
            var secondUv = new Point2d(second.ToU(IsTip(other) ? 0 : ChartAngle(other)), second.Heights.Clamp(other.Z));
            var point = first.Form.Spline.Evaluate(firstUv.X, firstUv.Y);
            if (_points.Any(contact => contact.Point.OffsetFrom(point).Length <= tolerance))
                return;
            RequireLift(Math.Max(BoundRadialPoint(first, firstUv.X, firstUv.Y, point),
                BoundRadialPoint(second, secondUv.X, secondUv.Y, point)));
            _points.Add(new(point, firstUv, secondUv));
        }

        private void RequireLift(double bound)
        {
            if (!(bound <= tolerance))
                throw new ArithmeticException("A cone intersection cannot be lifted within tolerance.");
        }
    }
}
