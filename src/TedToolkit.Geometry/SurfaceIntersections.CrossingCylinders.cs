// Adapts the paired ellipses and two-domain clipping of SolidCore's surface/cone/p3.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    /// <summary>Intersects two bounded circular cylinders of equal radius whose axes cross.</summary>
    /// <param name="first">The first cylinder.</param>
    /// <param name="firstDomain">Its increasing angle interval of at most one turn, in radians, and finite height interval.</param>
    /// <param name="second">The second cylinder.</param>
    /// <param name="secondDomain">Its increasing angle interval of at most one turn, in radians, and finite height interval.</param>
    /// <param name="tolerance">The finite positive model distance for both chart lifts. Axis separation and radius difference may each consume up to one quarter of this distance.</param>
    /// <returns>Clipped elliptic pieces and isolated contacts in the two rational charts.</returns>
    /// <remarks>A crossing node belongs to both ellipses when retained by their domains.
    /// A chart seam divides a piece. Curves and their parameter splines share an interval.</remarks>
    /// <exception cref="ArgumentNullException">Either cylinder is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A domain or the tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">The axes are parallel, their separation is too large, or the radii differ by too much.</exception>
    /// <exception cref="ArithmeticException">An ellipse or its lifts cannot be represented within tolerance.</exception>
    public static RadialSurfaceIntersection IntersectCrossingCylinders(CylinderSurface3d first, Bounds2d firstDomain,
        CylinderSurface3d second, Bounds2d secondDomain, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ValidateSectionTolerance(tolerance);
        if (Math.Abs(first.Radius - second.Radius) > tolerance / 4)
            throw new ArgumentException("The cylinder radii must agree within tolerance.", nameof(second));

        var a = new PairChart(first.Frame, first.Radius, 0, firstDomain, nameof(firstDomain));
        var b = new PairChart(second.Frame, second.Radius, 0, secondDomain, nameof(secondDomain));
        return BuildCrossingCylinderSections(a, b, tolerance);
    }

    private static RadialSurfaceIntersection BuildCrossingCylinderSections(PairChart first, PairChart second, double tolerance)
    {
        var firstAxis = first.Frame.ZAxis;
        var secondAxis = second.Frame.ZAxis;
        var normal = firstAxis.Cross(secondAxis);
        if (!normal.TryNormalizeDirection(out var x))
            throw new ArgumentException("The cylinder axes must cross at a nonzero angle.", nameof(second));
        var sine = normal.Dot(x);
        var cosine = Math.Clamp(firstAxis.Dot(secondAxis), -1, 1);
        var offset = second.Frame.Origin.OffsetFrom(first.Frame.Origin);
        if (!offset.IsFinite)
            throw new ArithmeticException("The displacement between the cylinder axes cannot be represented.");
        if (Math.Abs(offset.Dot(x)) > tolerance / 4)
            throw new ArgumentException("The cylinder axes must cross within tolerance.", nameof(second));
        var ha = offset.Cross(secondAxis).Dot(x) / sine;
        var hb = offset.Cross(firstAxis).Dot(x) / sine;
        var y = firstAxis.Cross(x);
        var otherY = secondAxis.Cross(x);
        var firstPhase = Math.Atan2(y.Dot(first.Frame.XAxis), x.Dot(first.Frame.XAxis));
        var secondPhase = Math.Atan2(otherY.Dot(second.Frame.XAxis), x.Dot(second.Frame.XAxis));
        var radius = first.Radius(ha);
        var hCos = radius * y.Dot(first.Frame.XAxis);
        var hSin = radius * y.Dot(first.Frame.YAxis);
        var builder = new CrossingCylinderSections(first, second, tolerance);
        foreach (var sign in new[] { 1d, -1d })
        {
            // The second radial ordinate is either the first ordinate or its
            // negative. The resulting two generator heights define ellipses.
            var slope = sign * cosine >= 0 ? sign * sine / (1 + sign * cosine) : (sign - cosine) / sine;
            builder.AddEllipse(sign, sign * firstPhase - secondPhase, new(ha, slope * hCos, slope * hSin),
                new(hb, -sign * slope * hCos, -sign * slope * hSin));
        }
        return builder.Result();
    }

    private sealed class CrossingCylinderSections(PairChart a, PairChart b, double tolerance)
    {
        private readonly List<RadialSurfaceIntersectionCurve> _curves = [];
        private readonly List<(ParameterInterval Angles, SectionHarmonic Height)> _arcDomains = [];
        private readonly List<(double Angle, SurfaceIntersectionSample Sample)> _contacts = [];

        public RadialSurfaceIntersection Result()
        {
            var points = new List<SurfaceIntersectionSample>();
            foreach (var (angle, sample) in _contacts)
            {
                var unit = UnitSectionCircle.Evaluate(angle);
                if (_arcDomains.Any(arc => CoversAngle(arc.Angles, angle) &&
                        Math.Abs(arc.Height.At(unit) - sample.FirstParameters.Y) <= tolerance) ||
                    points.Any(point => point.Point.OffsetFrom(sample.Point).Length <= tolerance))
                    continue;
                points.Add(sample);
            }
            return new(a.Form, b.Form, false, _curves.ToArray(), points.ToArray(), []);
        }

        public void AddEllipse(double sign, double offset, SectionHarmonic firstHeight, SectionHarmonic secondHeight)
        {
            var cuts = new List<CircleCut> { new(0, true), new(NormalizeSectionAngle(-sign * offset), true) };
            if (a.Width < Math.Tau)
                cuts.Add(new(a.Width, false));
            if (b.Width < Math.Tau)
                cuts.Add(new(NormalizeSectionAngle(sign * (b.Width - offset)), false));
            AddClipCuts(cuts, a.Heights, firstHeight.Constant, firstHeight.Cosine, firstHeight.Sine);
            AddClipCuts(cuts, b.Heights, secondHeight.Constant, secondHeight.Cosine, secondHeight.Sine);
            SnapRadialCuts(cuts, a.Width);
            var sections = ClipCircle(UnitSectionCircle, cuts, unit =>
            {
                var angle = CircleAngle(UnitSectionCircle, unit);
                return angle <= a.Width + AngularRoundoff &&
                    NormalizeSectionAngle(Math.FusedMultiplyAdd(sign, angle, offset)) <= b.Width + AngularRoundoff &&
                    SectionContains(a.Heights, firstHeight.At(unit)) && SectionContains(b.Heights, secondHeight.At(unit));
            });
            foreach (var range in sections.Arcs)
            {
                AddArc(range, sign, offset, firstHeight);
                _arcDomains.Add((range, firstHeight));
            }
            foreach (var unit in sections.Points)
            {
                var angle = CircleAngle(UnitSectionCircle, unit);
                var u = a.ToU(angle);
                var v = b.ToU(NormalizeSectionAngle(Math.FusedMultiplyAdd(sign, angle, offset)));
                var ha = a.Heights.Clamp(firstHeight.At(unit));
                var hb = b.Heights.Clamp(secondHeight.At(unit));
                var point = a.Form.Spline.Evaluate(u, ha);
                RequireCrossingLift(Math.Max(BoundRadialPoint(a, u, ha, point), BoundRadialPoint(b, v, hb, point)));
                _contacts.Add((angle, new(point, new(u, ha), new(v, hb))));
            }
        }

        private void AddArc(ParameterInterval angles, double sign, double offset, SectionHarmonic height)
        {
            var middle = Math.FusedMultiplyAdd(sign, angles.Min + angles.Length / 2, offset);
            offset += Math.Round((NormalizeSectionAngle(middle) - middle) / Math.Tau) * Math.Tau;
            var breaks = new List<double> { a.ToU(angles.Min) };
            var spatial = new List<Point3d>();
            var weights = new List<double>();
            var firstTrim = new List<Point3d>();
            var firstWeights = new List<double>();
            var secondTrim = new List<Point3d>();
            var secondWeights = new List<double>();
            var anchor = a.Heights.Min + a.Heights.Length / 2;
            var center = a.Frame.Origin.Along(a.Frame.ZAxis, anchor);
            var radius = a.Radius(anchor);
            var bound = 0d;
            var sourceAngle = angles.Min;
            foreach (var lastAngle in RadialChartSpanEnds(angles, sign, offset))
            {
                if (lastAngle - sourceAngle <= AngularRoundoff && lastAngle != angles.Max)
                    continue;
                var start = breaks[^1];
                var end = a.ToU(lastAngle);
                if (!(start < end))
                    continue;
                var c = secondTrim.Count == 0 ? b.ToU(Math.FusedMultiplyAdd(sign, sourceAngle, offset)) : secondTrim[^1].X;
                var d = b.ToU(Math.FusedMultiplyAdd(sign, lastAngle, offset));
                var ring = a.Form.Spline.CreateIsoCurveAtV(anchor, new(start, end));
                if (ring.ControlPoints.Length != 3)
                    throw new ArithmeticException("The cylinder section crosses an unresolved chart knot.");
                var points = ring.ControlPoints.ToArray();
                var w = ring.Weights.ToArray();
                for (var i = 0; i < points.Length; i++)
                {
                    var local = a.Frame.ToLocal(points[i].OffsetFrom(center));
                    var z = height.At(new(local.X / radius, local.Y / radius, 0));
                    points[i] = points[i].Along(a.Frame.ZAxis, z - anchor);
                }
                if (spatial.Count > 0)
                {
                    var scale = weights[^1] / w[0];
                    points[0] = spatial[^1];
                    w[0] = weights[^1];
                    w[1] *= scale;
                    w[2] *= scale;
                }
                var ratio = AngularWeightRatio(start, end, c, d, sign, offset);
                bound = Math.Max(bound, AppendTrim(a, start, end, 1, points, w, firstTrim, firstWeights));
                bound = Math.Max(bound, AppendTrim(b, c, d, ratio, points, w, secondTrim, secondWeights));
                spatial.AddRange(points.AsSpan(spatial.Count == 0 ? 0 : 1));
                weights.AddRange(w.AsSpan(weights.Count == 0 ? 0 : 1));
                breaks.Add(end);
                sourceAngle = lastAngle;
            }
            if (breaks.Count < 2 || breaks[^1] != a.ToU(angles.Max))
                throw new ArithmeticException("The cylinder section collapses in the spline chart.");
            RequireCrossingLift(bound);
            var trimKnots = ClampedKnots(breaks, 3);
            _curves.Add(new(new(2, spatial.ToArray(), ClampedKnots(breaks, 2), weights.ToArray()),
                new(3, firstTrim.ToArray(), trimKnots, firstWeights.ToArray()),
                new(3, secondTrim.ToArray(), trimKnots, secondWeights.ToArray()), bound, false));
        }

        private static double AppendTrim(PairChart chart, double start, double end, double ratio, Point3d[] points,
            double[] w, List<Point3d> controls, List<double> weights)
        {
            // Combine the rational linear angle with the rational quadratic
            // axial projection by multiplying their denominators.
            var h0 = chart.Heights.Clamp(chart.Frame.ToLocal(points[0]).Z);
            var h1 = chart.Frame.ToLocal(points[1]).Z;
            var h2 = chart.Heights.Clamp(chart.Frame.ToLocal(points[2]).Z);
            var headWeight = weights.Count == 0 ? w[0] : weights[^1];
            var scale = headWeight / w[0];
            Point3d[] uv = [controls.Count == 0 ? new(start, h0, 0) : controls[^1], default, default, new(end, h2, 0)];
            double[] trimWeights = [headWeight, 0, 0, scale * ratio * w[2]];
            SetInterior(1, 2 * w[1] / 3, ratio * w[0] / 3, h1, h0);
            SetInterior(2, w[2] / 3, 2 * ratio * w[1] / 3, h2, h1);
            var skip = controls.Count == 0 ? 0 : 1;
            controls.AddRange(uv.AsSpan(skip));
            weights.AddRange(trimWeights.AsSpan(skip));
            var span = SplineBasis.FindSpan(chart.Form.Spline.KnotsU, 2, start + (end - start) / 2);
            var lift = ComposeRadialLift(chart.Form.Spline, chart.Heights, uv, trimWeights, points[0], span);
            return BoundRadialResidual(lift, points, w, points[0]);

            void SetInterior(int i, double left, double right, double hLeft, double hRight)
            {
                var weight = left + right;
                var fraction = right / weight;
                uv[i] = new(Math.FusedMultiplyAdd(fraction, end - start, start),
                    Math.FusedMultiplyAdd(fraction, hRight - hLeft, hLeft), 0);
                trimWeights[i] = scale * weight;
            }
        }

        private void RequireCrossingLift(double bound)
        {
            if (!(bound <= tolerance))
                throw new ArithmeticException("A cylinder intersection cannot be lifted within tolerance.");
        }

        private static bool CoversAngle(ParameterInterval range, double angle) =>
            range.Min - AngularRoundoff <= angle && angle <= range.Max + AngularRoundoff ||
            angle <= AngularRoundoff && range.Max >= Math.Tau - AngularRoundoff;
    }
}
