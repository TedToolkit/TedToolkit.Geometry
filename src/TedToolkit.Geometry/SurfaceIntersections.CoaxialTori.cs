// Follows the bounded intersection contract of SolidCore's surface/surface/p2.rs.
namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    /// <summary>Intersects two bounded coaxial ring tori.</summary>
    /// <param name="first">The first torus.</param>
    /// <param name="firstDomain">Its sweep and tube angle intervals in radians, each of at most one turn.</param>
    /// <param name="second">The second torus, whose axis may be reversed.</param>
    /// <param name="secondDomain">Its sweep and tube angle intervals in radians, each of at most one turn.</param>
    /// <param name="tolerance">The finite positive model-space limit for the section lifts.</param>
    /// <returns>Clipped latitudes, isolated contacts, or common regions in the two rational charts.</returns>
    /// <exception cref="ArgumentNullException">Either torus is null.</exception>
    /// <exception cref="ArgumentException">The axes are distinct or a domain or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The result cannot be represented within tolerance.</exception>
    public static RadialSurfaceIntersection IntersectCoaxialTori(TorusSurface3d first, Bounds2d firstDomain,
        TorusSurface3d second, Bounds2d secondDomain, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        return IntersectCoaxialTori(
            new TorusFaceLabel(first.Frame, first.MajorRadius, first.MinorRadius, first.TubeStartRadians), firstDomain,
            new TorusFaceLabel(second.Frame, second.MajorRadius, second.MinorRadius, second.TubeStartRadians), secondDomain, tolerance);
    }

    /// <summary>Intersects two bounded coaxial ring, horn, or spindle tori.</summary>
    /// <param name="first">The first torus face label with positive radii.</param>
    /// <param name="firstDomain">Its sweep and tube angle intervals in radians, each of at most one turn.</param>
    /// <param name="second">The second torus face label with positive radii and a possibly reversed axis.</param>
    /// <param name="secondDomain">Its sweep and tube angle intervals in radians, each of at most one turn.</param>
    /// <param name="tolerance">The finite positive model-space limit for the section lifts.</param>
    /// <returns>Clipped sections, isolated contacts, or common regions in the two rational charts.</returns>
    /// <exception cref="ArgumentNullException">Either label is null.</exception>
    /// <exception cref="ArgumentException">The axes are distinct or a radius, phase, domain, or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The result cannot be represented within tolerance.</exception>
    public static RadialSurfaceIntersection IntersectCoaxialTori(TorusFaceLabel first, Bounds2d firstDomain,
        TorusFaceLabel second, Bounds2d secondDomain, double tolerance = 1e-6)
    {
        ValidateSectionTolerance(tolerance);
        return new CoaxialTorusSection(new(first, firstDomain, nameof(first), nameof(firstDomain)),
            new(second, secondDomain, nameof(second), nameof(secondDomain)), tolerance).Intersect();
    }

    private sealed class TorusSectionChart
    {
        public TorusSectionChart(TorusFaceLabel label, Bounds2d domain, string labelName, string domainName)
        {
            ArgumentNullException.ThrowIfNull(label, labelName);
            if (!(label.MajorRadius > 0 && double.IsFinite(label.MajorRadius) &&
                  label.MinorRadius > 0 && double.IsFinite(label.MinorRadius) && Math.Abs(label.TubeStartRadians) <= Math.Tau))
                throw new ArgumentOutOfRangeException(labelName);
            if (!(IsAngularWidth(domain.Width) && IsAngularWidth(domain.Height)))
                throw new ArgumentOutOfRangeException(domainName);
            var (s, c) = Math.SinCos(domain.Min.X);
            var x = label.Frame.XAxis.Scale(c).Add(label.Frame.YAxis.Scale(s));
            if (!Frame3d.TryCreateFromStep(label.Frame.Origin, label.Frame.ZAxis, x, out var frame))
                throw new ArithmeticException("The torus sweep frame cannot be represented.");
            Frame = frame;
            Major = label.MajorRadius;
            Minor = label.MinorRadius;
            Phase = Math.IEEERemainder(label.TubeStartRadians + Math.IEEERemainder(domain.Min.Y, Math.Tau), Math.Tau);
            Sweep = FullTurnOrWidth(domain.Width);
            Tube = FullTurnOrWidth(domain.Height);
            Form = SurfaceSplineForm.Create(new TorusFaceLabel(Frame, Major, Minor, Phase), new(0, 0, Sweep, Tube));
        }

        public Frame3d Frame { get; }
        public SurfaceSplineForm Form { get; }
        public double Major { get; }
        public double Minor { get; }
        public double Phase { get; }
        public double Sweep { get; }
        public double Tube { get; }

        public double TubeAngle(double signedRadius, double height) =>
            NormalizeSectionAngle(Math.Atan2(height, signedRadius - Major) - Phase);

        public Point2d Coordinates(double sweep, double tube) => new(Parameter(sweep, true), Parameter(tube, false));

        public BSplineCurve IsoCurve(bool variesU, double fixedParameter, ParameterInterval range) =>
            variesU ? Form.Spline.CreateIsoCurveAtV(fixedParameter, range) : Form.Spline.CreateIsoCurveAtU(fixedParameter, range);

        public double Parameter(double angle, bool variesU)
        {
            var parameter = ConicSplineForm.ParameterAtAngle(Math.Clamp(angle, 0, variesU ? Sweep : Tube));
            var knot = Math.Round(parameter);
            if (Math.Abs(parameter - knot) <= 64 * AngularRoundoff)
                parameter = knot;
            return (variesU ? Form.ModeledDomain.U : Form.ModeledDomain.V).Clamp(parameter);
        }

        private static double FullTurnOrWidth(double width) => width >= Math.Tau - AngularRoundoff ? Math.Tau : width;
        private static bool IsAngularWidth(double width) => width > 0 && width <= Math.Tau * (1 + AngularRoundoff);
    }

    private sealed partial class CoaxialTorusSection(TorusSectionChart first, TorusSectionChart second, double tolerance)
    {
        private readonly List<RadialSurfaceIntersectionCurve> _curves = [];
        private readonly List<SurfaceIntersectionSample> _points = [];
        private readonly List<RadialSurfaceOverlap> _overlaps = [];
        private double _axisSign;
        private double _height;
        private double _roundoff;
        private AngularMap _sweep;

        public RadialSurfaceIntersection Intersect()
        {
            var toSecond = new RadialFrameMap(first.Frame, second.Frame);
            var secondAxis = first.Frame.ZAxis.Cross(second.Frame.ZAxis);
            var scale = Math.Max(Math.Max(first.Major, second.Major), Math.Max(first.Minor, second.Minor));
            _roundoff = Math.Min(tolerance / 16, AngularRoundoff * scale);
            if (!toSecond.Origin.IsFinite)
                throw new ArithmeticException("The relative torus frames cannot be represented.");
            if (secondAxis.Length > AngularRoundoff || double.Hypot(toSecond.Origin.X, toSecond.Origin.Y) > _roundoff)
                throw new ArgumentException("The torus axes must be coaxial.", "second");
            _axisSign = Math.Sign(toSecond.Z.Z);
            _height = -_axisSign * toSecond.Origin.Z;
            _sweep = new(first.Sweep, second.Sweep, _axisSign, Math.Atan2(toSecond.X.Y, toSecond.X.X));
            var coincident = first.Major == second.Major && first.Minor == second.Minor && Math.Abs(_height) <= _roundoff;
            if (coincident)
                IntersectCommonSupport();
            else
            {
                IntersectMeridians(1);
                if (first.Major <= first.Minor || second.Major <= second.Minor)
                    IntersectMeridians(-1);
            }

            var isolated = _points.Where(sample =>
                !_overlaps.Any(overlap => overlap.FirstDomain.Contains(sample.FirstParameters) &&
                    overlap.SecondDomain.Contains(sample.SecondParameters)) &&
                !_curves.Any(curve => curve.Curve.ControlPoints[0].OffsetFrom(sample.Point).Length <= _roundoff ||
                    curve.Curve.ControlPoints[^1].OffsetFrom(sample.Point).Length <= _roundoff));
            return new(first.Form, second.Form, coincident, _curves.ToArray(), isolated.ToArray(), _overlaps.ToArray());
        }

        private void IntersectMeridians(int side)
        {
            // The mirrored second meridian represents matching points whose signed radii differ in sign.
            var a = new Circle3d(Frame3d.Identity.Translate(new(first.Major, 0, 0)), first.Minor);
            var b = new Circle3d(Frame3d.Identity.Translate(new(side * second.Major, _height, 0)), second.Minor);
            Span<Point3d> cuts = stackalloc Point3d[2];
            if (!a.TryIntersectProjectedCircle(b, cuts, out var count, out _, 0))
                throw new ArithmeticException("The torus meridians cannot be intersected.");
            if (count == 0 && !a.TryIntersectProjectedCircle(b, cuts, out count, out _, _roundoff))
                throw new ArithmeticException("The torus meridians cannot be intersected.");

            var sweep = _sweep with { Offset = _sweep.Offset + (side < 0 ? Math.PI : 0) };
            foreach (var cut in cuts[..count])
            {
                var v = first.TubeAngle(cut.X, cut.Y);
                var w = second.TubeAngle(side * cut.X, _axisSign * (cut.Y - _height));
                if (v > first.Tube + AngularRoundoff || w > second.Tube + AngularRoundoff)
                    continue;
                if (Math.Abs(cut.X) <= _roundoff)
                {
                    AddPoint(0, v, 0, w);
                    continue;
                }

                var common = sweep.Clip();
                foreach (var arc in common.Arcs)
                    AddIso(arc, v, w, sweep, variesU: true, tangent: count == 1);
                foreach (var point in common.Points)
                {
                    var u = CircleAngle(UnitSectionCircle, point);
                    AddPoint(u, v, sweep.Wrapped(u), w);
                }
            }
        }

        private void AddPoint(double u, double v, double s, double t)
        {
            var a = first.Coordinates(u, v);
            var b = second.Coordinates(s, t);
            var p = first.Form.Spline.Evaluate(a.X, a.Y);
            if (second.Form.Spline.Evaluate(b.X, b.Y).OffsetFrom(p).Length > tolerance)
                throw new ArithmeticException("A torus contact cannot be lifted within tolerance.");
            if (_points.All(point => point.Point.OffsetFrom(p).Length > _roundoff))
                _points.Add(new(p, a, b));
        }
    }

    private readonly record struct AngularMap(double Width, double SecondWidth, double Sign, double Offset)
    {
        public double Wrapped(double angle) => NormalizeSectionAngle(Math.FusedMultiplyAdd(Sign, angle, Offset));

        public double UnwrapOffset(ParameterInterval range)
        {
            var angle = Math.FusedMultiplyAdd(Sign, range.Midpoint, Offset);
            return Offset + Math.Round((NormalizeSectionAngle(angle) - angle) / Math.Tau) * Math.Tau;
        }

        public double Map(double angle, double offset) => Math.Clamp(Math.FusedMultiplyAdd(Sign, angle, offset), 0, SecondWidth);

        public CircleSections Clip()
        {
            var cuts = new List<CircleCut> { new(0, true), new(NormalizeSectionAngle(-Sign * Offset), true) };
            if (Width < Math.Tau)
                cuts.Add(new(Width, false));
            if (SecondWidth < Math.Tau)
                cuts.Add(new(NormalizeSectionAngle(Sign * (SecondWidth - Offset)), false));
            SnapRadialCuts(cuts, Width);
            var mapping = this;
            return ClipCircle(UnitSectionCircle, cuts, point =>
            {
                var angle = CircleAngle(UnitSectionCircle, point);
                return angle <= mapping.Width + AngularRoundoff && mapping.Wrapped(angle) <= mapping.SecondWidth + AngularRoundoff;
            });
        }

        public bool IsBoundary(double a, double b) =>
            IsTrimEdge(a, Width) || IsTrimEdge(b, SecondWidth);

        private static bool IsTrimEdge(double angle, double width) => width < Math.Tau &&
            (angle <= AngularRoundoff || Math.Abs(angle - width) <= AngularRoundoff);
    }
}
