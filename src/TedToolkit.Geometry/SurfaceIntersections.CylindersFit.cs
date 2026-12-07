namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class CylinderPairTrace
    {
        private void FitBranch(ParameterInterval arc, CircleCut[] knots, int sign)
        {
            var trace = new SectionTraceFit(a.Frame.Origin, tolerance);
            var start = arc.Min;
            foreach (var knot in knots)
            {
                if (start + AngularRoundoff < knot.Angle && knot.Angle < arc.Max - AngularRoundoff)
                {
                    FitPatch(trace, new(start, knot.Angle), sign);
                    start = knot.Angle;
                }
            }
            FitPatch(trace, new(start, arc.Max), sign);
            var fit = trace.Build();
            _curves.Add(new(fit.Curve, fit.First, fit.Second, Math.Max(fit.FirstBound, fit.SecondBound), false));
        }

        private void FitPatch(SectionTraceFit trace, ParameterInterval angles, int sign)
        {
            if (!TryTrace(angles.Midpoint, sign, out var center))
                throw new ArithmeticException("A retained cylinder branch has no finite center.");
            var near = NormalizeSectionAngle(center.Second.X);
            var firstPatch = SectionPatch.At(a.Form, new(a.ToU(center.First.X), center.First.Y));
            var secondPatch = SectionPatch.At(b.Form, new(b.ToU(near), center.Second.Y));
            var turnAtStart = IsSimpleTurn(angles.Min);
            var turnAtEnd = IsSimpleTurn(angles.Max);
            trace.FitPatch(firstPatch, secondPatch, angles, fraction =>
            {
                var angle = TraceAngle(angles, fraction, turnAtStart, turnAtEnd);
                if (!TryTrace(angle, sign, out var sample))
                    throw new ArithmeticException("A retained cylinder branch has no finite coordinates.");
                var around = sample.Second.X + Math.Round((near - sample.Second.X) / Math.Tau) * Math.Tau;
                return new(firstPatch.Active.Clamp(new(a.ToU(sample.First.X), sample.First.Y)),
                    secondPatch.Active.Clamp(new(b.ToU(around), sample.Second.Y)));
            });
        }
    }
}
