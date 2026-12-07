namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SphereTorusSection
    {
        private readonly record struct TorusFitSpan(ParameterInterval Angles, SectionPatch Torus, SectionPatch Sphere,
            double TubeReference, double Longitude)
        {
            public JoinDomain Domain => new(Torus.Active, Sphere.Active);
        }

        private readonly record struct JoinDomain(Bounds2d Torus, Bounds2d Sphere)
        {
            public JoinDomain Intersect(JoinDomain other)
            {
                if (!Torus.TryIntersect(other.Torus, out var torus) || !Sphere.TryIntersect(other.Sphere, out var sphere))
                    throw new ArithmeticException("Adjacent sphere and torus trace spans have no common chart boundary.");
                return new(torus, sphere);
            }
        }

        private void FitArc(ParameterInterval arc, CircleCut[] knots, int branch)
        {
            var fit = new SectionTraceFit(_frame.Origin, _tolerance);
            var spans = new List<TorusFitSpan>();
            var sweep = arc.Min;
            foreach (var knot in knots)
            {
                if (sweep + AngularRoundoff < knot.Angle && knot.Angle < arc.Max - AngularRoundoff)
                {
                    spans.Add(SelectSpan(new(sweep, knot.Angle), branch));
                    sweep = knot.Angle;
                }
            }
            spans.Add(SelectSpan(new(sweep, arc.Max), branch));
            var start = spans[0].Domain;
            for (var i = 0; i < spans.Count; i++)
            {
                var span = spans[i];
                // A cut can round to either side of a knot. Use the common
                // closed patch edge for the endpoint of both spans.
                var end = i + 1 < spans.Count ? span.Domain.Intersect(spans[i + 1].Domain) : span.Domain;
                FitPatch(fit, span, branch, start, end);
                start = end;
            }
            var result = fit.Build();
            _curves.Add(new(result.Curve, result.Second, result.First, result.SecondBound, result.FirstBound, false));
        }

        private TorusFitSpan SelectSpan(ParameterInterval angles, int branch)
        {
            var middle = Read(angles.Midpoint, branch);
            var tubeReference = NormalizeSectionAngle(middle.Tube);
            var near = _sphere.NearbyLongitude(middle.Point);
            var first = SectionPatch.At(_torus, TorusUv(angles.Midpoint, tubeReference));
            var second = SectionPatch.At(_sphere.Form, _sphere.TraceCoordinates(middle.Point, near, default, 0));
            return new(angles, first, second, tubeReference, near);
        }

        private void FitPatch(SectionTraceFit fit, TorusFitSpan span, int branch, JoinDomain start, JoinDomain end)
        {
            var angles = span.Angles;
            var startTurn = IsTurn(angles.Min);
            var endTurn = IsTurn(angles.Max);
            var centerAngle = CenterAngle + Math.Round((angles.Midpoint - CenterAngle) / Math.Tau) * Math.Tau;
            var centered = new ParameterInterval(angles.Min - centerAngle, angles.Max - centerAngle);
            var startPole = ReadPole(angles.Min, branch, Read(angles.Min, branch).Point);
            var endPole = ReadPole(angles.Max, branch, Read(angles.Max, branch).Point);
            fit.FitPatch(span.Torus, span.Sphere, angles, fraction =>
            {
                var sweep = TraceAngle(angles, fraction, startTurn, endTurn);
                var heading = TraceAngle(centered, fraction, startTurn, endTurn);
                var sample = Read(sweep, branch, heading, (fraction == 0 && startTurn) || (fraction == 1 && endTurn));
                var tube = sample.Tube + Math.Round((span.TubeReference - sample.Tube) / Math.Tau) * Math.Tau;
                var pole = fraction == 0 ? startPole : fraction == 1 ? endPole : 0;
                var direction = pole == 0 ? default : InwardDirection(sample, sweep, fraction == 0 ? 1 : -1);
                var domain = fraction == 0 ? start : fraction == 1 ? end : span.Domain;
                return new(domain.Torus.Clamp(TorusUv(sweep, tube)),
                    domain.Sphere.Clamp(_sphere.TraceCoordinates(sample.Point, span.Longitude, direction, pole)));
            });

            Vector3d InwardDirection(TubeSample sample, double sweep, int sign)
            {
                if (!IsTurn(sweep) && sample.Tangent.IsFinite && sample.Tangent.Length > _roundoff)
                    return sample.Tangent.Scale(sign);
                var inward = Read(Math.FusedMultiplyAdd(angles.Length * 1e-5, sign, sweep), branch);
                var tubeDirection = Math.Sign(Math.IEEERemainder(inward.Tube - sample.Tube, Math.Tau));
                if (tubeDirection != 0 && IsTurn(sweep))
                {
                    var (s, c) = Math.SinCos(sample.Tube + _phase);
                    var (sin, cos) = Math.SinCos(sweep);
                    return _frame.ToWorld(new Vector3d(-s * cos, -s * sin, c)).Scale(tubeDirection);
                }
                return inward.Point.OffsetFrom(sample.Point);
            }
        }

        private TubeSample Read(double angle, int branch, double? heading = null, bool? turn = null)
        {
            if (!TryRead(angle, branch, out var sample, heading, turn))
                throw new ArithmeticException($"The sphere and torus trace has no finite tube angle at sweep {angle:R}.");
            return sample;
        }

        private int ReadPole(double sweep, int branch, Point3d point)
        {
            foreach (var cut in _boundaries)
                if (cut.SpherePole != 0 && (cut.Branch == 0 || cut.Branch == branch) && SameTorusAngle(sweep, cut.Cut.Angle))
                    return cut.SpherePole;
            var local = _sphere.Frame.ToLocal(point);
            return double.Hypot(local.X, local.Y) <= _roundoff &&
                Math.Abs(Math.Abs(local.Z) - _sphereRadius) <= _roundoff ? Math.Sign(local.Z) : 0;
        }
    }
}
