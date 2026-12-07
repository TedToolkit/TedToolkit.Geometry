namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class ConePairTrace
    {
        private void FitArc(ParameterInterval arc, CircleCut[] knots, int branch)
        {
            var fit = new SectionTraceFit(first.Frame.Origin, tolerance);
            var angle = arc.Min;
            foreach (var knot in knots)
            {
                if (angle + AngularRoundoff < knot.Angle && knot.Angle < arc.Max - AngularRoundoff)
                {
                    FitPatch(fit, new(angle, knot.Angle), branch);
                    angle = knot.Angle;
                }
            }
            FitPatch(fit, new(angle, arc.Max), branch);
            var section = fit.Build();
            _curves.Add(new(section.Curve, section.First, section.Second,
                Math.Max(section.FirstBound, section.SecondBound), false));
        }

        private void FitPatch(SectionTraceFit fit, ParameterInterval angles, int branch)
        {
            var center = Read(angles.Midpoint);
            var near = ChartAngle(center.Other);
            var a = SectionPatch.At(first.Form, new(first.ToU(angles.Midpoint), center.Height));
            var b = SectionPatch.At(second.Form, new(second.ToU(near), center.Other.Z));
            var startTurn = IsTurn(angles.Min);
            var endTurn = IsTurn(angles.Max);
            var startTip = AtSecondTip(angles.Min, Read(angles.Min).Other);
            var endTip = AtSecondTip(angles.Max, Read(angles.Max).Other);
            var startLongitude = startTip ? ApexLongitude(angles.Min, 1) : 0;
            var endLongitude = endTip ? ApexLongitude(angles.Max, -1) : 0;
            fit.FitPatch(a, b, angles, fraction =>
            {
                var angle = TraceAngle(angles, fraction, startTurn, endTurn);
                var sample = Read(angle);
                var longitude = fraction == 0 && startTip ? startLongitude :
                    fraction == 1 && endTip ? endLongitude : ChartAngle(sample.Other);
                longitude += Math.Round((near - longitude) / Math.Tau) * Math.Tau;
                return new(a.Active.Clamp(new(first.ToU(angle), sample.Height)),
                    b.Active.Clamp(new(second.ToU(longitude), sample.Other.Z)));
            });

            ConeSample Read(double angle)
            {
                if (!TrySample(angle, branch, out var sample, includeApex: true))
                    throw new ArithmeticException($"A cone trace has no finite root at angle {angle:R}.");
                return sample;
            }

            double ApexLongitude(double angle, int direction)
            {
                var innerAngle = Math.FusedMultiplyAdd(direction, angles.Length * 1e-5, angle);
                var inside = Read(innerAngle).Other;
                var endpoint = Read(angle);
                return LimitingConeAngle(angle, endpoint.Height, direction, inside.OffsetFrom(new(0, 0, _secondApexHeight)));
            }
        }

        private double LimitingConeAngle(double angle, double height, int approach, Vector3d guide)
        {
            // The tangent at the second apex must lie in the first tangent
            // plane and on the second cone of directions.
            var (sin, cos) = Math.SinCos(angle);
            var tangent = _toSecond.Direction(new(-sin, cos, 0)).Scale(approach * first.Radius(height));
            var generator = _toSecond.Direction(LocalGenerator(first, angle));
            var reference = guide.TryNormalizeDirection(out var unit) ? unit : guide;
            var best = double.NegativeInfinity;
            var longitude = NormalizeSectionAngle(Math.Atan2(guide.Y, guide.X));
            var direction = new Vector3d(generator.X, generator.Y, second.Slope * generator.Z);
            var point = new Vector3d(tangent.X, tangent.Y, second.Slope * tangent.Z);
            var a = RadialQuadricProduct(direction, direction);
            var b = RadialQuadricProduct(point, direction);
            var c = RadialQuadricProduct(point, point);
            if (Math.Abs(a) <= AngularRoundoff * direction.LengthSquared)
            {
                Select(generator.Scale(Math.Sign(second.Slope * generator.Z)));
                if (b != 0)
                    Select(tangent.Add(generator.Scale(-.5 * c / b)));
            }
            else
            {
                var radical = Math.Sqrt(Math.Max(0, Math.FusedMultiplyAdd(b, b, -a * c)));
                var q = -b - Math.CopySign(radical, b);
                Select(tangent.Add(generator.Scale(q / a)));
                if (q != 0)
                    Select(tangent.Add(generator.Scale(c / q)));
            }
            return longitude;

            void Select(Vector3d candidate)
            {
                if (second.Slope * candidate.Z <= 0 || !candidate.TryNormalizeDirection(out var candidateDirection))
                    return;
                var score = candidateDirection.Dot(reference);
                if (score > best)
                {
                    best = score;
                    longitude = NormalizeSectionAngle(Math.Atan2(candidate.Y, candidate.X));
                }
            }
        }

        private bool AtSecondTip(double angle, Point3d sample) =>
            SameConeAngle(angle, _secondApexAngle) && Math.Abs(sample.Z - _secondApexHeight) <= roundoff &&
            IsTip(sample);
    }
}
