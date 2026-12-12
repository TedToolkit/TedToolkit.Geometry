// Adapts analytic projection and pole classification in SolidCore's eval/surface.rs and eval/collapse.rs. See NOTICE.

namespace TedToolkit.Geometry;

public static partial class SurfaceBoundaryExtent
{
    internal sealed partial class ExtentChart
    {
        private const double UnitRoundoff = 1.1102230246251565e-16;
        private readonly IBrepFaceLabel? _label;
        private readonly ISurface3d? _surface;
        private readonly SurfaceProjector? _projector;
        private readonly Frame3d _frame;
        private readonly double _periodU;
        private readonly double _periodV;
        private readonly (double Upper, double Lower) _placementScale;

        private ExtentChart(IBrepFaceLabel label, Frame3d frame, double periodV = 0)
        {
            _label = label;
            _frame = frame;
            _periodU = Math.Tau;
            _periodV = periodV;
        }

        private ExtentChart(ISurface3d surface)
        {
            _surface = surface is PeriodicSplineSurface3d periodic ? periodic.Spline : surface;
            _projector = new(surface);
            (_periodU, _periodV) = surface switch
            {
                BSplineSurface spline => Periods(spline.DomainU, spline.DomainV, SplineClosure.GetClosedAxes(spline)),
                HomogeneousBSplineSurface homogeneous => Periods(homogeneous.DomainU, homogeneous.DomainV, SplineClosure.GetClosedAxes(homogeneous)),
                PeriodicSplineSurface3d wrapped => (wrapped.IsPeriodicU ? wrapped.DomainU.Length : 0, wrapped.IsPeriodicV ? wrapped.DomainV.Length : 0),
                PlacedRevolutionSurface3d r => r.ProfileParameterFirst ? (r.ProfilePeriod ?? 0, Math.Tau) : (Math.Tau, r.ProfilePeriod ?? 0),
                _ => default,
            };
            if (surface is PlacedRevolutionSurface3d revolution)
                _placementScale = PlacementScale(revolution.Placement);
        }

        public bool CanWind => _label is CylinderFaceLabel or ConeFaceLabel;

        public static ExtentChart FromSurface(ISurface3d surface) => surface switch
        {
            CylinderSurface3d cylinder => FromLabel(new CylinderFaceLabel(cylinder.Frame, cylinder.Radius)),
            ConeSurface3d cone => FromLabel(new ConeFaceLabel(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians)),
            SphereSurface3d sphere => FromLabel(new SphereFaceLabel(sphere.Frame, sphere.Radius)),
            TorusSurface3d torus => FromLabel(new TorusFaceLabel(torus.Frame, torus.MajorRadius, torus.MinorRadius, torus.TubeStartRadians)),
            _ => new(surface),
        };

        public static ExtentChart FromLabel(IBrepFaceLabel label) => label switch
        {
            CylinderFaceLabel cylinder when Positive(cylinder.Radius) => new(label, cylinder.Frame),
            ConeFaceLabel cone when cone.RadiusAtOrigin >= 0 && double.IsFinite(cone.RadiusAtOrigin) && Math.Abs(cone.HalfAngleRadians) < Math.PI / 2 =>
                new(label, cone.Frame),
            SphereFaceLabel sphere when Positive(sphere.Radius) => new(label, sphere.Frame),
            TorusFaceLabel torus when Positive(torus.MajorRadius) && Positive(torus.MinorRadius) && Math.Abs(torus.TubeStartRadians) <= Math.Tau =>
                new(label, torus.Frame, Math.Tau),
            RevolutionFaceLabel revolution => new(revolution.Revolution),
            _ => throw new NotSupportedException("The face label has no supported analytic chart."),
        };

        private static bool Positive(double value) => value > 0 && double.IsFinite(value);

        public double Period(int axis) => axis == 0 ? _periodU : _periodV;

        internal (double Start, double End) PeriodRange(int axis) => _surface switch
        {
            BSplineSurface spline => axis == 0 ? spline.DomainU : spline.DomainV,
            HomogeneousBSplineSurface spline => axis == 0 ? spline.DomainU : spline.DomainV,
            PlacedRevolutionSurface3d r when (axis == 0) == r.ProfileParameterFirst =>
                (r.ProfileDomain.Min, r.ProfileDomain.Max),
            _ => (0, Period(axis)),
        };

        public Point2d Unwrap(Point2d point, Point2d near) =>
            new(Nearest(point.X, near.X, _periodU), Nearest(point.Y, near.Y, _periodV));

        public bool TryReadPlanarSplineBounds(SurfaceBoundaryEdge edge, out Bounds2d bounds)
        {
            bounds = default;
            if (_surface is not PlanarSurface3d plane || edge.Curve is not (BSplineCurve or HomogeneousBSplineCurve))
                return false;
            var projected = SurfaceParameterCurves.OnPlane(plane, edge.Curve, edge.Interval) switch
            {
                BSplineCurve2d polynomial => polynomial.EmbeddedCurve,
                HomogeneousBSplineCurve2d rational => rational.EmbeddedCurve,
                _ => null,
            };
            if (projected is null || !projected.TryToBSplineCurve(out var spline))
                return false;
            var extent = spline.GetEdgeExtremumBounds(edge.Interval, includeNativeKnots: false);
            bounds = new(extent.Min.X, extent.Min.Y, extent.Max.X, extent.Max.Y);
            return bounds.IsDefined;
        }

        public bool TryProject(Point3d point, Point2d? hint, out Point2d uv,
            double maximumDistance = double.PositiveInfinity, bool preferHint = false)
        {
            uv = default;
            if (!point.IsFinite)
                return false;
            if (_projector is { } projector)
            {
                var reach = preferHint ? maximumDistance : double.PositiveInfinity;
                if (!projector.TryProject(point, out var projection, reach, hint) || projection.Distance > maximumDistance)
                    return false;
                uv = projection.Parameters;
            }
            else
            {
                var (angle, radius, height) = SurfaceProjector.ReadRadialCoordinates(_frame, point, hint?.X ?? 0);
                var meridian = _label switch
                {
                    ConeFaceLabel cone => SurfaceProjector.ProjectConeMeridian(radius, height, cone.RadiusAtOrigin, Math.Tan(cone.HalfAngleRadians)),
                    SphereFaceLabel => Math.Atan2(height, radius),
                    TorusFaceLabel torus => PeriodicParameterMath.PositiveRemainder(
                        Math.Atan2(height, radius - torus.MajorRadius) - torus.TubeStartRadians, Math.Tau),
                    _ => height,
                };
                uv = new(angle, meridian);
            }
            if (hint is { } near)
                uv = Unwrap(uv, near);
            return double.IsFinite(uv.X) && double.IsFinite(uv.Y);
        }

        public SurfaceSingularDirections PoleAt(Point2d uv, double reach)
        {
            if (_label is { } label)
                return label.TryClassifyAnalyticPoles(uv, out var poles, reach)
                    ? poles
                    : throw new ArithmeticException("The analytic surface's poles could not be classified.");
            return _surface switch
            {
                PlacedRevolutionSurface3d revolution => RevolutionPole(revolution, uv, reach),
                BSplineSurface spline => ClassifySplinePoles(new(spline), uv, reach),
                HomogeneousBSplineSurface spline => ClassifySplinePoles(new(spline), uv, reach),
                _ => SurfaceSingularDirections.None,
            };
        }

        public bool TryEvaluatePoint(Point2d uv, out Point3d point)
        {
            point = default;
            try
            {
                if (_surface is { } surface)
                {
                    var wrapped = WrapForEvaluation(uv);
                    point = surface.Evaluate(wrapped.X, wrapped.Y);
                }
                else
                {
                    point = ReadAnalyticPoint(uv);
                }
                return point.IsFinite;
            }
            catch (Exception error) when (error is ArithmeticException or ArgumentOutOfRangeException)
            {
                return false;
            }
        }

        // Match the analytic point expressions in SolidCore eval/surface.rs::SurfaceEval::derivs.
        private Point3d ReadAnalyticPoint(Point2d uv)
        {
            var (sinU, cosU) = Math.SinCos(uv.X);
            var radial = _frame.XAxis.Scale(cosU).Add(_frame.YAxis.Scale(sinU));
            var axis = _frame.XAxis.Cross(_frame.YAxis);
            var origin = _frame.Origin;
            switch (_label)
            {
                case CylinderFaceLabel cylinder:
                    return origin.Along(axis, uv.Y).Along(radial, cylinder.Radius);
                case ConeFaceLabel cone:
                    var radius = cone.RadiusAtOrigin + uv.Y * Math.Tan(cone.HalfAngleRadians);
                    return origin.Along(axis, uv.Y).Along(radial, radius);
                case SphereFaceLabel sphere:
                    var (sinLatitude, cosLatitude) = Math.SinCos(uv.Y);
                    return origin.Along(radial.Scale(cosLatitude).Add(axis.Scale(sinLatitude)), sphere.Radius);
                case TorusFaceLabel torus:
                    var (sinTube, cosTube) = Math.SinCos(uv.Y + torus.TubeStartRadians);
                    var ring = torus.MajorRadius + torus.MinorRadius * cosTube;
                    return origin.Along(radial, ring).Along(axis, torus.MinorRadius * sinTube);
                default:
                    throw new InvalidOperationException("The analytic chart has no surface label.");
            }
        }

        private SurfaceSingularDirections ClassifySplinePoles(CertifiedSplinePartials.Net net, Point2d uv, double reach) =>
            CertifiedSplinePartials.TryClassifyNear(net, WrapForEvaluation(uv), reach, out var directions)
                ? directions
                : throw new ArithmeticException("The spline isocurves could not be classified within the supplied reach.");

        private SurfaceSingularDirections RevolutionPole(PlacedRevolutionSurface3d revolution, Point2d uv, double reach)
        {
            var profile = revolution.Profile;
            if (profile is LineSegment3d or BSplineCurve or HomogeneousBSplineCurve)
                return revolution.TryClassifyCollapsedIsocurves(uv.X, uv.Y, out var directions, reach)
                    ? directions
                    : throw new ArithmeticException("The placed revolution's poles could not be classified.");

            var parameter = revolution.ProfileParameterFirst ? uv.X : uv.Y;
            if (revolution.ProfilePeriod.HasValue)
                parameter = PeriodicParameterMath.WrapInto(parameter, revolution.ProfileDomain);
            var point = profile.Evaluate(parameter);
            var delta = point.OffsetFrom(revolution.AxisOrigin);
            var axis = revolution.UnitAxis;
            var radius = delta.Subtract(axis.Scale(delta.Dot(axis))).Length;
            var error = Gamma(32) * (point.OffsetFrom(default).Length + revolution.AxisOrigin.OffsetFrom(default).Length);
            var angular = IsCircleCollapsed(radius, error, reach, _placementScale.Upper);
            var along = IsCurveCollapsed(profile, reach, _placementScale.Upper, _placementScale.Lower);
            return revolution.ProfileParameterFirst ? U(along) | V(angular) : U(angular) | V(along);
        }

        public bool TryReadTurnRate(SurfaceBoundaryEdge edge, double t, double tolerance, out double turns, out bool atApex)
        {
            turns = 0;
            atApex = false;
            var side = t == edge.Interval.Max ? SplineKnotSide.Left : SplineKnotSide.Right;
            Point3d point;
            try
            {
                point = edge.Curve.Evaluate(t, side);
            }
            catch (Exception error) when (error is ArithmeticException or ArgumentOutOfRangeException)
            {
                return false;
            }
            if (!TryProject(point, null, out var uv))
                return false;
            atApex = _label is ConeFaceLabel && PoleAt(uv, tolerance) != SurfaceSingularDirections.None;
            if (atApex)
                return true;
            var local = _frame.ToLocal(point);
            var radius = double.Hypot(local.X, local.Y);
            if (!(radius > 0 && double.IsFinite(radius)))
                return radius == 0;

            try
            {
                var tangent = _frame.ToLocal(edge.Curve.EvaluateJet(t, side).FirstDerivative);
                if (tangent.IsFinite)
                {
                    // Measure instantaneous azimuth rather than differencing across a short step
                    // that might still contain a whole turn.
                    var rate = ScaledNumber.DifferenceOfProducts(ScaledNumber.From(local.X / radius), ScaledNumber.From(tangent.Y),
                        ScaledNumber.From(local.Y / radius), ScaledNumber.From(tangent.X));
                    turns = Math.Abs(rate.Multiply(ScaledNumber.From(edge.Interval.Length))
                        .Divide(ScaledNumber.From(radius)).Divide(ScaledNumber.From(Math.Tau)).ToDouble());
                    return double.IsFinite(turns);
                }
            }
            catch (Exception error) when (error is ArithmeticException or ArgumentOutOfRangeException)
            {
                // Position evaluation can stay finite when the derivative does not fit in double.
            }
            return TryProbeTurnRate(edge, t, point, out turns);
        }

        private bool TryProbeTurnRate(SurfaceBoundaryEdge edge, double t, Point3d point, out double turns)
        {
            turns = 0;
            if (!TryProject(point, null, out var uv))
                return false;
            var step = edge.Interval.Length * 1e-6;
            for (var i = 0; i < 30; i++, step *= .5)
            {
                var other = t + step <= edge.Interval.Max ? t + step : t - step;
                if (other == t)
                    return false;
                Point3d next;
                try
                {
                    next = edge.Curve.Evaluate(other);
                }
                catch (Exception error) when (error is ArithmeticException or ArgumentOutOfRangeException)
                {
                    return false;
                }
                if (!TryProject(next, uv, out var following))
                    return false;
                var delta = Math.Abs(following.X - uv.X);
                if (delta >= ConicSplineForm.QuarterTurn)
                    continue;
                turns = delta / Math.Abs(other - t) * (edge.Interval.Length / Math.Tau);
                return double.IsFinite(turns);
            }
            return false;
        }

        public double AngularReach(ParameterInterval height, double reach) => _label switch
        {
            CylinderFaceLabel cylinder => SurfaceSplineForm.Reach(reach, cylinder.Radius),
            ConeFaceLabel cone => SurfaceSplineForm.Reach(reach,
                SurfaceSplineForm.WidestConeRadius(cone.RadiusAtOrigin, Math.Tan(cone.HalfAngleRadians), height)),
            _ => 0,
        };

        internal Point2d WrapForEvaluation(Point2d uv) => _surface switch
        {
            BSplineSurface spline => new(WrapU(uv.X, spline.DomainU), WrapV(uv.Y, spline.DomainV)),
            HomogeneousBSplineSurface spline => new(WrapU(uv.X, spline.DomainU), WrapV(uv.Y, spline.DomainV)),
            _ => uv,
        };

        internal (ParameterInterval? U, ParameterInterval? V) NaturalBounds => _surface switch
        {
            BSplineSurface spline => (new(spline.DomainU.Start, spline.DomainU.End), new(spline.DomainV.Start, spline.DomainV.End)),
            HomogeneousBSplineSurface spline => (new(spline.DomainU.Start, spline.DomainU.End), new(spline.DomainV.Start, spline.DomainV.End)),
            PlacedRevolutionSurface3d r => r.ProfileParameterFirst ? (r.ProfileDomain, null) : (null, r.ProfileDomain),
            _ when _label is SphereFaceLabel => (null, new(-Math.PI / 2, Math.PI / 2)),
            _ => default,
        };

        private double WrapU(double coordinate, (double Start, double End) domain) =>
            _periodU > 0 ? PeriodicParameterMath.WrapInto(coordinate, new(domain.Start, domain.End)) : SnapEnd(coordinate, domain);

        private double WrapV(double coordinate, (double Start, double End) domain) =>
            _periodV > 0 ? PeriodicParameterMath.WrapInto(coordinate, new(domain.Start, domain.End)) : SnapEnd(coordinate, domain);

        private static double SnapEnd(double coordinate, (double Start, double End) domain)
        {
            // Evaluating a spline on a constant chart boundary can round just beyond its end.
            var slack = Gamma(16) * Math.Max(domain.End - domain.Start, Math.Max(Math.Abs(domain.Start), Math.Abs(domain.End)));
            if (coordinate < domain.Start && domain.Start - coordinate <= slack)
                return domain.Start;
            if (coordinate > domain.End && coordinate - domain.End <= slack)
                return domain.End;
            return coordinate;
        }

        private static (double U, double V) Periods((double Start, double End) u, (double Start, double End) v, (bool U, bool V) closed) =>
            (closed.U ? u.End - u.Start : 0, closed.V ? v.End - v.Start : 0);

        private static double Nearest(double value, double near, double period) =>
            period > 0 ? value + WholePeriods((near - value) / period) * period : value;

        private static SurfaceSingularDirections U(bool flag) => flag ? SurfaceSingularDirections.U : SurfaceSingularDirections.None;
        private static SurfaceSingularDirections V(bool flag) => flag ? SurfaceSingularDirections.V : SurfaceSingularDirections.None;
        private static double Gamma(double operations) => operations * UnitRoundoff / (1 - operations * UnitRoundoff);

        private static bool IsCircleCollapsed(double radius, double roundoff, double reach, double scale) =>
            SurfacePoleQueries.CircleIsCollapsed(radius, roundoff, reach, scale);

        private static (double Upper, double Lower) PlacementScale(Transform3d placement)
        {
            var (x, y, z) = (placement.XAxis, placement.YAxis, placement.ZAxis);
            var rows = Math.Max(Math.Abs(x.X) + Math.Abs(y.X) + Math.Abs(z.X),
                Math.Max(Math.Abs(x.Y) + Math.Abs(y.Y) + Math.Abs(z.Y), Math.Abs(x.Z) + Math.Abs(y.Z) + Math.Abs(z.Z)));
            var columns = Math.Max(Math.Abs(x.X) + Math.Abs(x.Y) + Math.Abs(x.Z),
                Math.Max(Math.Abs(y.X) + Math.Abs(y.Y) + Math.Abs(y.Z), Math.Abs(z.X) + Math.Abs(z.Y) + Math.Abs(z.Z)));
            var upper = Math.Sqrt(rows) * Math.Sqrt(columns) * (1 + Gamma(12));
            var lower = Math.Abs(x.Cross(y).Dot(z)) * (1 - Gamma(16)) / upper / upper;
            if (!(upper > 0 && double.IsFinite(upper) && lower > 0 && double.IsFinite(lower)))
                throw new ArithmeticException("A revolution's placement cannot be certified as nonsingular.");
            return (upper, lower);
        }

        internal static bool IsCurveCollapsed(ICurve3d curve, double reach, double upper = 1, double lower = 1)
        {
            if (curve is Circle3d circle)
                return IsCircleCollapsed(circle.Radius, 0, reach, upper);
            if (curve is Ellipse3d ellipse)
                return IsCircleCollapsed(Math.Max(ellipse.XRadius, ellipse.YRadius), 0, reach, upper);
            if (curve is CircularArc3d arc)
                return IsCircleCollapsed(arc.Circle.Radius * Math.Sin(Math.Min(Math.PI, arc.SweepAngle) / 2), 0, reach, upper);
            if (curve is EllipticalArc3d ellipseArc)
            {
                var radius = Math.Max(ellipseArc.Ellipse.XRadius, ellipseArc.Ellipse.YRadius);
                return IsCircleCollapsed(radius * Math.Sin(Math.Min(Math.PI, Math.Abs(ellipseArc.SweepRadians)) / 2), 0, reach, upper);
            }
            if (curve is Line3d unbounded)
                return unbounded.Direction == default;
            if (curve is LineSegment3d line)
                return ClassifyBox(new(line.Start, line.End), 1, reach, upper);
            if (curve is Polyline3d polyline)
            {
                var bounds = Bounds3d.Empty;
                foreach (var point in polyline.Points)
                    bounds = bounds.Include(point);
                return ClassifyBox(bounds, 1, reach, upper);
            }
            if (curve is BSplineCurve spline)
            {
                var bounds = new Bounds3d(spline.ControlPoints[0]);
                foreach (var p in spline.ControlPoints[1..])
                    bounds = bounds.Include(p);
                return ClassifyBox(bounds, spline.Degree, reach, upper);
            }

            if (curve is not HomogeneousBSplineCurve homogeneous)
                throw new NotSupportedException("The generating curve has no supported collapse test.");
            var box = Bounds3d.Empty;
            var sign = Math.Sign(homogeneous.ControlPoints[0].Weight);
            var finiteHull = sign != 0;
            foreach (var control in homogeneous.ControlPoints)
            {
                if (Math.Sign(control.Weight) != sign || !control.TryGetCartesianPoint(out var point))
                {
                    finiteHull = false;
                    continue;
                }
                box = box.Include(point);
            }
            if (finiteHull)
                return ClassifyBox(box, homogeneous.Degree, reach, upper);
            if (!(reach > 0))
                return false;
            var points = new List<Point3d>(3);
            double[] parameters = [curve.DomainStart, curve.DomainStart / 2 + curve.DomainEnd / 2, curve.DomainEnd];
            foreach (var parameter in parameters)
                if (homogeneous.TryEvaluate(parameter, out var point))
                    points.Add(point);
            for (var i = 0; i < points.Count; i++)
                for (var j = i + 1; j < points.Count; j++)
                {
                    var scale = points[i].MaximumMagnitude + points[j].MaximumMagnitude;
                    if (lower * (points[i].OffsetFrom(points[j]).Length - Gamma(16 + 4d * homogeneous.Degree) * scale) > reach)
                        return false;
                }
            throw new ArithmeticException("The reach of a mixed-sign isocurve cannot be decided.");
        }

        private static bool ClassifyBox(Bounds3d box, int degree, double reach, double scale)
        {
            var diameter = box.Size.Length;
            var error = Gamma(16 + 8d * degree) * box.MaximumMagnitude;
            return diameter <= error || (reach > 0 && scale * (diameter + error) <= reach);
        }
    }
}
