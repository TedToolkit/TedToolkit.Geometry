using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class TorusPlaneSection
    {
        private const int TorusTrimDegree = 3;
        private const int TorusLiftDegree = 4 * TorusTrimDegree;

        private sealed class TorusSplineTrace
        {
            public readonly List<double> Breaks = [0];
            public readonly List<Point3d> TorusUv = [];
            public readonly List<Point3d> Spatial = [];
            public readonly List<Point3d> PlaneUv = [];
            public readonly List<double> Weights = [];
            public double PlaneBound;
            public double TorusBound;
        }

        private readonly record struct TorusPatch(int U, int V, Bounds2d Domain, Bounds2d Active);

        private readonly record struct TorusLift(Point3d[] Spatial, Point3d[] PlaneUv, double[] Weights,
            double PlaneBound, double TorusBound);

        private void FitTraceSpan(TorusSplineTrace trace, double sweepStart, double sweepEnd, double nearTube, int branch)
        {
            FitTraceSpan(trace, new(sweepStart, sweepEnd), ReadUv);

            Point2d ReadUv(double t)
            {
                // Sweep speed vanishes at a turn so square-root tube branches
                // have finite speed at either end of a fitted interval.
                var sine = Math.Sin(Math.PI * t / 2);
                var sweep = t == 1 ? sweepEnd : Math.FusedMultiplyAdd(sweepEnd - sweepStart, sine * sine, sweepStart);
                if (!TryTube(sweep, branch, out var tube))
                    throw new ArithmeticException("A retained torus branch has no finite tube coordinate.");
                tube += Math.Round((nearTube - tube) / Math.Tau) * Math.Tau;
                return _chart.ModeledDomain.Clamp(new(SnapTorusParameter(ToParameter(sweep, true)),
                    SnapTorusParameter(ToParameter(tube, false))));
            }
        }

        private void FitTraceSpan(TorusSplineTrace trace, ParameterInterval span, Func<double, Point2d> readUv)
        {
            var startTime = trace.Breaks[^1];
            var surface = _chart.Spline;
            var middle = readUv(.5);
            var u = SplineBasis.FindSpan(surface.KnotsU, 2, middle.X);
            var v = SplineBasis.FindSpan(surface.KnotsV, 2, middle.Y);
            var domain = new Bounds2d(surface.KnotsU[u], surface.KnotsV[v], surface.KnotsU[u + 1], surface.KnotsV[v + 1]);
            if (!domain.TryIntersect(_chart.ModeledDomain, out var active))
                throw new ArithmeticException("A torus trace span lies outside the rational chart.");
            var patch = new TorusPatch(u - 2, v - 2, domain, active);
            Fit(0, 1, 0);

            void Fit(double from, double to, int depth)
            {
                var a = trace.TorusUv.Count == 0 ? active.Clamp(readUv(from)) : new(trace.TorusUv[^1].X, trace.TorusUv[^1].Y);
                var b = active.Clamp(readUv(to));
                var mid = from + (to - from) / 2;
                var (c, d) = InterpolateCubicControls(a, b, readUv(from + (to - from) / 3), readUv(from + 2 * (to - from) / 3));
                Point2d[] uv = [a, active.Clamp(c), active.Clamp(d), b];
                if (active.Clamp(a) == a && ComposeTorusLift(trace, patch, uv) is { } lift &&
                    lift.PlaneBound <= _tolerance && lift.TorusBound <= _tolerance &&
                    FollowsBranch(uv, from, to))
                {
                    var skip = trace.TorusUv.Count == 0 ? 0 : 1;
                    foreach (var point in uv.AsSpan(skip))
                        trace.TorusUv.Add(new(point.X, point.Y, 0));
                    trace.Spatial.AddRange(lift.Spatial.AsSpan(skip));
                    trace.PlaneUv.AddRange(lift.PlaneUv.AsSpan(skip));
                    trace.Weights.AddRange(lift.Weights.AsSpan(skip));
                    trace.Breaks.Add(startTime + to);
                    trace.PlaneBound = Math.Max(trace.PlaneBound, lift.PlaneBound);
                    trace.TorusBound = Math.Max(trace.TorusBound, lift.TorusBound);
                    return;
                }
                if (depth == 22 || !(startTime + from < startTime + mid && startTime + mid < startTime + to))
                    throw new ArithmeticException($"The torus trace cannot be certified within tolerance on [{span.Min:R}, {span.Max:R}].");
                Fit(from, mid, depth + 1);
                Fit(mid, to, depth + 1);
            }

            bool FollowsBranch(Point2d[] uv, double from, double to)
            {
                for (var sample = 1; sample <= 3; sample++)
                {
                    var q = sample * .25;
                    var c = 1 - q;
                    var w0 = c * c * c;
                    var w1 = 3 * c * c * q;
                    var w2 = 3 * c * q * q;
                    var w3 = q * q * q;
                    var fitted = new Point2d(w0 * uv[0].X + w1 * uv[1].X + w2 * uv[2].X + w3 * uv[3].X,
                        w0 * uv[0].Y + w1 * uv[1].Y + w2 * uv[2].Y + w3 * uv[3].Y);
                    fitted = active.Clamp(fitted);
                    var exact = readUv(from + (to - from) * q);
                    if (surface.Evaluate(fitted.X, fitted.Y).OffsetFrom(surface.Evaluate(exact.X, exact.Y)).Length > _tolerance / 2)
                        return false;
                }
                return true;
            }
        }

        private static double SnapTorusParameter(double parameter)
        {
            var knot = Math.Round(parameter);
            return Math.Abs(parameter - knot) <= 64 * AngularRoundoff ? knot : parameter;
        }

        private TorusLift? ComposeTorusLift(TorusSplineTrace trace, TorusPatch patch, Point2d[] uv)
        {
            var u = QuadraticBasis(Array.ConvertAll(uv, point => NormalizePatchCoordinate(point.X, patch.Domain.U)));
            var v = QuadraticBasis(Array.ConvertAll(uv, point => NormalizePatchCoordinate(point.Y, patch.Domain.V)));
            var surface = _chart.Spline;
            var sw = new Interval[TorusLiftDegree + 1];
            var sx = new Interval[sw.Length];
            var sy = new Interval[sw.Length];
            var sz = new Interval[sw.Length];
            var origin = _frame.Origin;
            for (var i = 0; i <= 2; i++)
            for (var j = 0; j <= 2; j++)
            {
                var coefficients = RoundedBernstein.Product(u[i], v[j]);
                var index = (patch.U + i) * surface.ControlPointCountV + patch.V + j;
                var point = surface.ControlPoints[index];
                var weight = surface.Weights[index];
                var x = (Interval)point.X - origin.X;
                var y = (Interval)point.Y - origin.Y;
                var z = (Interval)point.Z - origin.Z;
                for (var k = 0; k < sw.Length; k++)
                {
                    var w = coefficients[k] * weight;
                    sw[k] += w;
                    sx[k] += w * x;
                    sy[k] += w * y;
                    sz[k] += w * z;
                }
            }

            var points = new Point3d[sw.Length];
            var weights = new double[sw.Length];
            var planeUv = new Point3d[sw.Length];
            var connect = trace.Weights.Count != 0;
            var factor = connect ? trace.Weights[^1] / Midpoint(sw[0]) : 1;
            var floor = double.PositiveInfinity;
            var weightError = 0d;
            var controlError = 0d;
            var radius = 0d;
            var planeBound = 0d;
            for (var k = 0; k < sw.Length; k++)
            {
                var w = sw[k] * factor;
                if (!(w.Low > 0))
                    return null;
                floor = Math.Min(floor, w.Low);
                weights[k] = connect && k == 0 ? trace.Weights[^1] : Midpoint(w);
                weightError = Math.Max(weightError, (w - weights[k]).Magnitude);
                var x = sx[k] / sw[k];
                var y = sy[k] / sw[k];
                var z = sz[k] / sw[k];
                var point = connect && k == 0 ? trace.Spatial[^1] :
                    new(origin.X + Midpoint(x), origin.Y + Midpoint(y), origin.Z + Midpoint(z));
                if (!point.IsFinite || !double.IsFinite(weights[k]))
                    return null;
                points[k] = point;
                var px = (Interval)point.X - origin.X;
                var py = (Interval)point.Y - origin.Y;
                var pz = (Interval)point.Z - origin.Z;
                controlError = Math.Max(controlError, Magnitude(x - px, y - py, z - pz));
                radius = Math.Max(radius, Magnitude(px, py, pz));
                var projected = _planeDomain.Clamp(ProjectToPlane(_plane, point));
                planeUv[k] = new(projected.X, projected.Y, 0);
                planeBound = Math.Max(planeBound, BoundPlaneLift(_plane, projected, point));
            }
            // Compare the exact composed controls first, then bound the change
            // in their convex weights after rounding the shared denominator.
            var torusBound = ((Interval)controlError + (Interval)radius * 2 * weightError / floor).High;
            return new(points, planeUv, weights, planeBound, torusBound);

            static double Midpoint(Interval interval) => interval.Low + (interval.High - interval.Low) / 2;
        }

        private void CommitTrace(TorusSplineTrace trace)
        {
            if (trace.Spatial.Count == 0)
                return;
            var spatialKnots = ClampedKnots(trace.Breaks, TorusLiftDegree);
            var weights = trace.Weights.ToArray();
            var curve = new BSplineCurve(TorusLiftDegree, trace.Spatial.ToArray(), spatialKnots, weights);
            var uv = new BSplineCurve(TorusTrimDegree, trace.TorusUv.ToArray(), ClampedKnots(trace.Breaks, TorusTrimDegree));
            var plane = new BSplineCurve(TorusLiftDegree, trace.PlaneUv.ToArray(), spatialKnots, weights);
            _curves.Add(new(curve, uv, plane, trace.PlaneBound, false) { TorusLiftDeviationBound = trace.TorusBound });
        }
    }
}
