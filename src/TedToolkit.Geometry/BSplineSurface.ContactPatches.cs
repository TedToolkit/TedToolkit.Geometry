using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal IEnumerable<ContactHull> ReadContactHulls(Bounds2d domain, Point3d origin, double scale)
    {
        var spansU = ReadSpans(_knotsU, DegreeU, domain.U);
        var spansV = ReadSpans(_knotsV, DegreeV, domain.V);
        foreach (var (u, spanU) in spansU)
        foreach (var (v, spanV) in spansV)
            yield return new(this, new(u, v), spanU, spanV, origin, scale);
    }

    internal sealed class ContactHull
    {
        private readonly BSplineSurface _surface;
        private readonly int _spanU;
        private readonly int _spanV;
        private readonly Point3d _origin;
        private readonly double _scale;
        private readonly (Interval X, Interval Y, Interval Z)[] _controls;

        internal ContactHull(BSplineSurface surface, Bounds2d domain, int spanU, int spanV, Point3d origin, double scale)
        {
            _surface = surface;
            _spanU = spanU;
            _spanV = spanV;
            _origin = origin;
            _scale = scale;
            Domain = domain;
            _controls = Array.ConvertAll(ExtractSectionControls(surface, domain, spanU, spanV, origin, scale), ReadDistanceControl);
            var (x, y, z) = _controls[0];
            foreach (var point in _controls)
            {
                x = x.Hull(point.X);
                y = y.Hull(point.Y);
                z = z.Hull(point.Z);
            }
            Box = (x, y, z);
        }

        internal Bounds2d Domain { get; }
        internal (Interval X, Interval Y, Interval Z) Box { get; }
        internal double Size => Math.Max(Box.X.High - Box.X.Low, Math.Max(Box.Y.High - Box.Y.Low, Box.Z.High - Box.Z.Low));
        internal Vector3d Center => new(Midpoint(Box.X), Midpoint(Box.Y), Midpoint(Box.Z));

        internal Interval Project(Vector3d direction)
        {
            var extent = Project(_controls[0], direction);
            foreach (var point in _controls)
                extent = extent.Hull(Project(point, direction));
            return extent;

            static Interval Project((Interval X, Interval Y, Interval Z) point, Vector3d direction) =>
                point.X * direction.X + point.Y * direction.Y + point.Z * direction.Z;
        }

        internal (Interval X, Interval Y, Interval Z) EnclosePoint(Bounds2d uv, Point3d roundedPoint)
        {
            var (x, y, z) = Domain.Contains(uv.Min) && Domain.Contains(uv.Max)
                ? EncloseKnownCell(uv) : EncloseAcrossKnots(uv);
            return (x.Hull(((Interval)roundedPoint.X - _origin.X) / _scale),
                y.Hull(((Interval)roundedPoint.Y - _origin.Y) / _scale),
                z.Hull(((Interval)roundedPoint.Z - _origin.Z) / _scale));

            (Interval X, Interval Y, Interval Z) EncloseKnownCell(Bounds2d region)
            {
                if (region.Width > 0 || region.Height > 0)
                    return WithDomain(region).Box;
                var controls = ExtractSectionControls(_surface, region, _spanU, _spanV, _origin, _scale);
                return ReadDistanceControl(controls[0]);
            }

            (Interval X, Interval Y, Interval Z) EncloseAcrossKnots(Bounds2d region)
            {
                using var parts = _surface.ReadContactHulls(region, _origin, _scale).GetEnumerator();
                if (!parts.MoveNext())
                    throw new ArithmeticException("The trim point enclosure lies outside the modeled surface.");
                var (px, py, pz) = parts.Current.Box;
                while (parts.MoveNext())
                {
                    var next = parts.Current.Box;
                    px = px.Hull(next.X);
                    py = py.Hull(next.Y);
                    pz = pz.Hull(next.Z);
                }
                return (px, py, pz);
            }
        }

        internal double PointEnclosureWidth(Bounds2d uv, Point3d roundedPoint)
        {
            var (x, y, z) = EnclosePoint(uv, roundedPoint);
            var width = ReadDistanceLength(((Interval)x.High - x.Low, (Interval)y.High - y.Low,
                (Interval)z.High - z.Low));
            return (width * _scale).High;
        }

        internal bool CanSplit(bool alongU)
        {
            var range = alongU ? Domain.U : Domain.V;
            return range.Min < range.Midpoint && range.Midpoint < range.Max;
        }

        internal (ContactHull First, ContactHull Second) Split(bool alongU)
        {
            var range = alongU ? Domain.U : Domain.V;
            var left = new ParameterInterval(range.Min, range.Midpoint);
            var right = new ParameterInterval(range.Midpoint, range.Max);
            return alongU ? (WithDomain(new(left, Domain.V)), WithDomain(new(right, Domain.V))) :
                (WithDomain(new(Domain.U, left)), WithDomain(new(Domain.U, right)));
        }

        internal (double U, double V) EstimateAxisVariation(Vector3d direction)
        {
            var stride = _surface.DegreeV + 1;
            var u = 0d;
            var v = 0d;
            for (var i = 0; i < _controls.Length; i++)
            {
                var here = ReadMidpoint(_controls[i]);
                if (i >= stride)
                    u = Math.Max(u, Math.Abs(here.Subtract(ReadMidpoint(_controls[i - stride])).Dot(direction)));
                if (i % stride > 0)
                    v = Math.Max(v, Math.Abs(here.Subtract(ReadMidpoint(_controls[i - 1])).Dot(direction)));
            }
            return (u * _surface.DegreeU, v * _surface.DegreeV);

            static Vector3d ReadMidpoint((Interval X, Interval Y, Interval Z) point) =>
                new(Midpoint(point.X), Midpoint(point.Y), Midpoint(point.Z));
        }

        private ContactHull WithDomain(Bounds2d domain) => new(_surface, domain, _spanU, _spanV, _origin, _scale);

        private static double Midpoint(Interval interval) => .5 * interval.Low + .5 * interval.High;
    }
}
