namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed class ConeRayFamily
    {
        private readonly Vector3d _center;
        private readonly Vector3d _axis;
        private readonly Vector3d _east;
        private readonly Vector3d _north;
        private readonly double _radius;
        private readonly double _radiusChange;
        private readonly Vector3d _crossCenter;
        private readonly Vector3d _crossEast;
        private readonly Vector3d _crossNorth;
        private double _lineAngle = double.NaN;
        private Vector3d _lineDirection;
        private Vector3d _linePoint;
        private Vector3d _lineEast;
        private Vector3d _lineNorth;
        private bool _doubleLineFactor;

        public ConeRayFamily(PairChart first, PairChart second, RadialFrameMap map)
        {
            var basePoint = map.Point(new(0, 0, first.Heights.Min));
            var center = new Vector3d(basePoint.X, basePoint.Y, second.Radius(basePoint.Z));
            var axis = Encode(map.Z);
            var east = Encode(map.X);
            var north = Encode(map.Y);
            var radius = first.Radius(first.Heights.Min);
            var radiusChange = first.Slope * first.Heights.Length;
            var scale = Math.Max(center.MaximumMagnitude,
                Math.Max(axis.MaximumMagnitude * first.Heights.Length,
                    Math.Max(east.MaximumMagnitude, north.MaximumMagnitude) * Math.Max(radius, Math.Abs(radiusChange))));
            if (!(scale > 0 && double.IsFinite(scale)))
                throw new ArithmeticException("The relative cone generator coordinates cannot be represented.");

            _center = center.Divide(scale);
            _axis = axis.Scale(first.Heights.Length / scale);
            _east = east;
            _north = north;
            _radius = radius / scale;
            _radiusChange = radiusChange / scale;
            _crossCenter = _center.Cross(_axis);
            _crossEast = CrossHarmonic(_east);
            _crossNorth = CrossHarmonic(_north);

            Vector3d Encode(Vector3d v) => new(v.X, v.Y, second.Slope * v.Z);
            Vector3d CrossHarmonic(Vector3d v) => _center.Cross(v.Scale(_radiusChange)).Add(v.Scale(_radius).Cross(_axis));
        }

        public List<double> TurnAngles() => CircleQuadricAngles(_crossCenter, _crossEast, _crossNorth);

        public List<double> ApexTurnAngles(double apex)
        {
            var point = _center.Add(_axis.Scale(apex));
            var cuts = new List<CircleCut>();
            AddCircularRoots(cuts, -RadialQuadricProduct(point, _axis),
                _radiusChange * RadialQuadricProduct(point, _east), _radiusChange * RadialQuadricProduct(point, _north));
            return cuts.Select(cut => cut.Angle).ToList();
        }

        public List<double> LinearAngles() => CircleQuadricAngles(_axis, _east.Scale(_radiusChange), _north.Scale(_radiusChange));

        public void FactorGenerator(double angle)
        {
            _lineAngle = angle;
            var (sin, cos) = Math.SinCos(angle);
            _lineEast = _east.Scale(cos).Add(_north.Scale(sin));
            _lineNorth = _east.Scale(-sin).Add(_north.Scale(cos));
            _linePoint = _center.Add(_lineEast.Scale(_radius));
            _lineDirection = _axis.Add(_lineEast.Scale(_radiusChange));
            var p = RadialQuadricProduct(_linePoint, _lineNorth);
            var d = RadialQuadricProduct(_lineDirection, _lineNorth);
            var magnitude = _lineNorth.Length * Math.Max(_linePoint.Length, _lineDirection.Length);
            _doubleLineFactor = Math.Max(Math.Abs(p), Math.Abs(d)) <= AngularRoundoff * magnitude;
        }

        public bool TryRoot(double angle, int branch, bool turn, double apex, out double fraction)
        {
            var (a, b, c, discriminant) = double.IsNaN(_lineAngle) ? Coefficients(angle) : FactoredCoefficients(angle);
            fraction = double.NaN;
            var generator = !double.IsNaN(_lineAngle) && SameConeAngle(angle, _lineAngle);
            if (double.IsFinite(apex))
            {
                var atApex = Math.FusedMultiplyAdd(a, apex, b);
                if (turn && !generator || branch * atApex >= 0)
                    fraction = apex;
                else if (a != 0)
                    fraction = apex - 2 * atApex / a;
                return double.IsFinite(fraction);
            }

            if (a == 0)
            {
                if (branch * b > 0)
                    fraction = -.5 * c / b;
                return double.IsFinite(fraction);
            }
            var roundoff = AngularRoundoff * (b * b + Math.Abs(a * c));
            if (discriminant < -roundoff && !turn)
                return false;
            if (turn && !generator)
                discriminant = 0;
            var root = Math.Sqrt(Math.Max(0, discriminant));
            var denominator = -b - branch * root;
            fraction = branch * b > 0 && denominator != 0 ? c / denominator : (-b + branch * root) / a;
            return double.IsFinite(fraction);
        }

        private (double A, double B, double C, double Discriminant) Coefficients(double angle)
        {
            var (sin, cos) = Math.SinCos(angle);
            var direction = _east.Scale(cos).Add(_north.Scale(sin));
            var point = _center.Add(direction.Scale(_radius));
            var step = _axis.Add(direction.Scale(_radiusChange));
            var cross = _crossCenter.Add(_crossEast.Scale(cos)).Add(_crossNorth.Scale(sin));
            return (RadialQuadricProduct(step, step), RadialQuadricProduct(point, step), RadialQuadricProduct(point, point),
                RadialQuadricProduct(cross, cross));
        }

        private (double A, double B, double C, double Discriminant) FactoredCoefficients(double angle)
        {
            // At a common generator all three coefficients vanish. Cancel the
            // angular half-chord before taking the limiting roots.
            var (sin, cos) = Math.SinCos((angle - _lineAngle) / 2);
            var offset = _lineNorth.Scale(cos).Subtract(_lineEast.Scale(sin));
            var square = RadialQuadricProduct(offset, offset);
            var linear = offset;
            if (_doubleLineFactor)
                linear = _lineEast.Scale(-.5);
            else
                square *= 2 * sin;
            var dotPoint = RadialQuadricProduct(_linePoint, linear);
            var dotDirection = RadialQuadricProduct(_lineDirection, linear);
            var a = _radiusChange * (2 * dotDirection + _radiusChange * square);
            var b = _radius * dotDirection + _radiusChange * (dotPoint + _radius * square);
            var c = _radius * (2 * dotPoint + _radius * square);
            return (a, b, c, Math.FusedMultiplyAdd(b, b, -a * c));
        }
    }

    private static bool SameConeAngle(double first, double second) =>
        Math.Abs(Math.IEEERemainder(first - second, Math.Tau)) <= 4 * AngularRoundoff;
}
