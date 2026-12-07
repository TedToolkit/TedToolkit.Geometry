namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class TorusRadialSection
    {
        private void FitTrace(ParameterInterval sweep, int branch, int count, double middleTube)
        {
            var startTurn = IsTraceTurn(sweep.Min);
            var endTurn = IsTraceTurn(sweep.Max);
            var mid = RadialPoint(sweep.Midpoint, middleTube);
            var near = Angle(mid);
            var torusPatch = SectionPatch.At(_torus, TorusUv(sweep.Midpoint, middleTube));
            var radialPatch = SectionPatch.At(_radial.Form, new(_radial.ToU(near), mid.Z));
            var start = EndTube(sweep.Min, sweep.Evaluate(1e-5), startTurn);
            var end = EndTube(sweep.Max, sweep.Evaluate(1 - 1e-5), endTurn);
            var startDirection = EndAngle(sweep.Min, sweep.Evaluate(1e-6), start);
            var endDirection = EndAngle(sweep.Max, sweep.Evaluate(1 - 1e-6), end);
            var fit = new SectionTraceFit(_frame.Origin, _tolerance);
            fit.FitPatch(torusPatch, radialPatch, sweep, fraction =>
            {
                var angle = TraceAngle(sweep, fraction, startTurn, endTurn);
                var guess = Math.FusedMultiplyAdd(fraction, end - start, start);
                var tube = fraction == 0 ? start : fraction == 1 ? end : InnerTube(angle, guess);
                var point = RadialPoint(angle, tube);
                var longitude = fraction == 0 ? startDirection : fraction == 1 ? endDirection : Angle(point);
                return new(torusPatch.Active.Clamp(TorusUv(angle, tube)),
                    radialPatch.Active.Clamp(new(_radial.ToU(Around(longitude, near)), point.Z)));
            });
            var result = fit.Build();
            _curves.Add(new(result.Curve, result.First, result.Second, Math.Max(result.FirstBound, result.SecondBound), false));

            double EndTube(double angle, double inward, bool turn)
            {
                var expected = InnerTube(inward, middleTube);
                var candidates = EndpointAngles(angle, turn);
                var value = FindNearest(candidates, expected);
                if (!double.IsFinite(value))
                    throw new ArithmeticException($"A torus and radial trace has no root at sweep {angle:R}.");
                return Around(value, middleTube);
            }

            double EndAngle(double angle, double inward, double tube)
            {
                var point = RadialPoint(angle, tube);
                if (double.Hypot(point.X, point.Y) > _roundoff)
                    return Angle(point);
                return Angle(RadialPoint(inward, InnerTube(inward, middleTube)));
            }

            double InnerTube(double angle, double expected)
            {
                var roots = TubeAngles(angle);
                var candidate = roots.Length == count ? Around(roots[branch], middleTube) : FindNearest(roots, expected);
                if (double.IsFinite(candidate))
                    return candidate;
                throw new ArithmeticException($"A torus and radial trace has no interior root at sweep {angle:R}.");
            }
        }
    }
}
