namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class OffAxisSphereRadialTrace
    {
        private void FitBranch(ParameterInterval arc, CircleCut[] knots, int branch)
        {
            var fit = new SectionTraceFit(radial.Frame.Origin, tolerance);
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
            _arcs.Add(new(section.Curve, section.Second, section.First, section.SecondBound)
            {
                RadialLiftDeviationBound = section.FirstBound,
            });
        }

        private void FitPatch(SectionTraceFit fit, ParameterInterval angles, int branch)
        {
            var centerSample = Read(angles.Midpoint);
            var near = sphere.NearbyLongitude(centerSample.Point);
            var first = SectionPatch.At(radial.Form, new(radial.ToU(angles.Midpoint), centerSample.Height));
            var second = SectionPatch.At(sphere.Form, sphere.TraceCoordinates(centerSample.Point, near, default, 0));
            var turnAtStart = IsTurn(angles.Min);
            var turnAtEnd = IsTurn(angles.Max);
            var startPole = PoleAt(angles.Min, branch, Read(angles.Min).Point);
            var endPole = PoleAt(angles.Max, branch, Read(angles.Max).Point);
            fit.FitPatch(first, second, angles, fraction =>
            {
                var angle = TraceAngle(angles, fraction, turnAtStart, turnAtEnd);
                var sample = Read(angle);
                var pole = fraction == 0 ? startPole : fraction == 1 ? endPole : 0;
                var direction = pole == 0 ? default : InwardTangent(sample, angle, fraction == 0);
                return new(first.Active.Clamp(new(radial.ToU(angle), sample.Height)),
                    second.Active.Clamp(sphere.TraceCoordinates(sample.Point, near, direction, pole)));
            });

            RaySample Read(double angle)
            {
                if (!TryRead(angle, branch, out var sample))
                    throw new ArithmeticException("A retained sphere and radial branch has no finite coordinates.");
                return sample;
            }

            Vector3d InwardTangent(RaySample sample, double angle, bool atStart)
            {
                var sign = atStart ? 1 : -1;
                if (sample.Tangent.IsFinite && sample.Tangent.Length > RadialRoundoff)
                    return sample.Tangent.Scale(sign);
                var inwardAngle = Math.FusedMultiplyAdd(sign, angles.Length * 1e-5, angle);
                return Read(inwardAngle).Point.OffsetFrom(sample.Point);
            }
        }

        private int PoleAt(double angle, int branch, Point3d point)
        {
            foreach (var cut in _sphereBoundaries)
                if (cut.Pole != 0 && (cut.Branch == 0 || cut.Branch == branch) && NearAngle(cut.Cut.Angle, angle))
                    return cut.Pole;
            var local = sphere.Frame.ToLocal(point);
            return double.Hypot(local.X, local.Y) <= RadialRoundoff &&
                Math.Abs(Math.Abs(local.Z) - sphereRadius) <= RadialRoundoff ? Math.Sign(local.Z) : 0;
        }
    }
}
