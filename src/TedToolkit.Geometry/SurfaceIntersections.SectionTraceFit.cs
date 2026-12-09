using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private readonly record struct SectionUvPair(Point2d First, Point2d Second);

    private readonly record struct SectionPatch(BSplineSurface Surface, int SpanU, int SpanV, Bounds2d Knots, Bounds2d Active,
        BSplineSurface.SectionLiftPatch? SplineLift = null)
    {
        public static SectionPatch At(SurfaceSplineForm form, Point2d coordinate)
        {
            var surface = form.Spline;
            var uv = form.ModeledDomain.Clamp(coordinate);
            var u = SplineBasis.FindSpan(surface.KnotsU, 2, uv.X);
            var v = SplineBasis.FindSpan(surface.KnotsV, surface.DegreeV, uv.Y);
            var knots = new Bounds2d(surface.KnotsU[u], surface.KnotsV[v], surface.KnotsU[u + 1], surface.KnotsV[v + 1]);
            if (!knots.TryIntersect(form.ModeledDomain, out var active))
                throw new ArithmeticException("A section trace is outside its modeled chart.");
            return new(surface, u, v, knots, active);
        }

        public static SectionPatch At(BSplineSurface surface, Bounds2d domain, Point2d coordinate, Point3d origin)
        {
            var uv = domain.Clamp(coordinate);
            var u = SplineBasis.FindSpan(surface.KnotsU, surface.DegreeU, uv.X);
            var v = SplineBasis.FindSpan(surface.KnotsV, surface.DegreeV, uv.Y);
            var knots = new Bounds2d(surface.KnotsU[u], surface.KnotsV[v], surface.KnotsU[u + 1], surface.KnotsV[v + 1]);
            if (!knots.TryIntersect(domain, out var active))
                throw new ArithmeticException("A section trace is outside its active spline cell.");
            return new(surface, u, v, knots, active, new(surface, knots, u, v, origin));
        }

        public RadialLift Compose(Point3d[] uv, Point3d origin)
        {
            if (SplineLift is not null)
            {
                var lift = SplineLift.Compose(uv);
                return new(lift.X, lift.Y, lift.Z, lift.W);
            }
            return Surface.DegreeV == 1 ? ComposeRadialLift(Surface, Knots.V, uv, PolynomialWeights, origin, SpanU) :
                ComposeQuadraticPatchLift(Surface, SpanU - 2, SpanV - 2, Knots,
                    Array.ConvertAll(uv, point => new Point2d(point.X, point.Y)), origin);
        }

        private static readonly double[] PolynomialWeights = [1, 1, 1, 1];
    }

    private sealed class SectionTraceFit(Point3d origin, double tolerance)
    {
        private const int TrimDegree = 3;
        private readonly List<double> _breaks = [0];
        private readonly List<Point3d> _first = [];
        private readonly List<Point3d> _second = [];
        private readonly List<Point3d> _spatial = [];
        private readonly List<double> _weights = [];
        private double _firstBound;
        private double _secondBound;
        private int _spatialDegree;

        public void FitPatch(SectionPatch firstPatch, SectionPatch secondPatch, ParameterInterval traceInterval,
            Func<double, SectionUvPair> read, bool monotoneU = true,
            Func<double, (Vector2d First, Vector2d Second)>? derivative = null, double duration = 1,
            int maximumDepth = 24, int maximumAcceptedSpans = int.MaxValue)
        {
            var startTime = _breaks[^1];
            Fit(0, 1, 0);

            void Fit(double from, double to, int depth)
            {
                if (_breaks.Count - 1 >= maximumAcceptedSpans)
                    throw new ArithmeticException("The section trace exceeded its span budget.");
                var length = to - from;
                var middle = from + length / 2;
                var start = read(from);
                var end = read(to);
                Point3d[] first;
                Point3d[] second;
                if (derivative is null)
                {
                    var third = read(from + length / 3);
                    var twoThirds = read(from + 2 * length / 3);
                    first = Cubic(firstPatch.Active, _first, start.First, end.First, third.First, twoThirds.First, monotoneU);
                    second = Cubic(secondPatch.Active, _second, start.Second, end.Second, third.Second, twoThirds.Second, false);
                }
                else
                {
                    var (startA, startB) = derivative(from);
                    var (endA, endB) = derivative(to);
                    first = Hermite(firstPatch.Active, _first, start.First, end.First, startA, endA, length);
                    second = Hermite(secondPatch.Active, _second, start.Second, end.Second, startB, endB, length);
                }
                if (IsInside(firstPatch.Active, first[0]) && IsInside(secondPatch.Active, second[0]) && FollowsBranch(first, from, length))
                {
                    var firstLift = firstPatch.Compose(first, origin);
                    var secondLift = secondPatch.Compose(second, origin);
                    if (TryAppend(first, second, firstLift, secondLift, Time(to)))
                        return;
                }
                if (depth == maximumDepth || !(Time(from) < Time(middle) && Time(middle) < Time(to)))
                    throw new ArithmeticException($"The section trace cannot be certified on [{traceInterval.Min:R}, {traceInterval.Max:R}].");
                Fit(from, middle, depth + 1);
                Fit(middle, to, depth + 1);
            }

            bool FollowsBranch(Point3d[] trim, double from, double length)
            {
                var spline = firstPatch.Surface;
                for (var i = 1; i < 4; i++)
                {
                    var q = i / 4d;
                    var s = 1 - q;
                    var approximate = firstPatch.Active.Clamp(new Point2d(
                        s * s * s * trim[0].X + 3 * s * s * q * trim[1].X + 3 * s * q * q * trim[2].X + q * q * q * trim[3].X,
                        s * s * s * trim[0].Y + 3 * s * s * q * trim[1].Y + 3 * s * q * q * trim[2].Y + q * q * q * trim[3].Y));
                    var near = read(Math.FusedMultiplyAdd(q, length, from)).First;
                    if (spline.Evaluate(approximate.X, approximate.Y).OffsetFrom(spline.Evaluate(near.X, near.Y)).Length > tolerance / 3)
                        return false;
                }
                return true;
            }

            double Time(double fraction) => Math.FusedMultiplyAdd(duration, fraction, startTime);
        }

        public (BSplineCurve Curve, BSplineCurve First, BSplineCurve Second, double FirstBound, double SecondBound) Build()
        {
            var trims = ClampedKnots(_breaks, TrimDegree);
            return (new(_spatialDegree, _spatial.ToArray(), ClampedKnots(_breaks, _spatialDegree), _weights.ToArray()),
                new(TrimDegree, _first.ToArray(), trims), new(TrimDegree, _second.ToArray(), trims), _firstBound, _secondBound);
        }

        private static bool IsInside(Bounds2d bounds, Point3d point) =>
            bounds.U.Contains(point.X) && bounds.V.Contains(point.Y);

        private static Point3d[] Hermite(Bounds2d patch, List<Point3d> previous, Point2d a, Point2d b,
            Vector2d start, Vector2d end, double length)
        {
            if (previous.Count > 0)
                a = new(previous[^1].X, previous[^1].Y);
            var c = patch.Clamp(a.Along(start, length / 3));
            var d = patch.Clamp(b.Along(end, -length / 3));
            return [new(a.X, a.Y, 0), new(c.X, c.Y, 0), new(d.X, d.Y, 0), new(b.X, b.Y, 0)];
        }

        private static Point3d[] Cubic(Bounds2d patch, List<Point3d> previous, Point2d a, Point2d b,
            Point2d third, Point2d twoThirds, bool monotoneU)
        {
            if (previous.Count > 0)
                a = new(previous[^1].X, previous[^1].Y);
            var (c, d) = InterpolateCubicControls(a, b, third, twoThirds);
            c = patch.Clamp(c);
            d = patch.Clamp(d);
            if (monotoneU)
            {
                var u0 = Math.Clamp(c.X, Math.Min(a.X, b.X), b.X);
                c = new(u0, c.Y);
                d = new(Math.Clamp(d.X, u0, b.X), d.Y);
            }
            return [new(a.X, a.Y, 0), new(c.X, c.Y, 0), new(d.X, d.Y, 0), new(b.X, b.Y, 0)];
        }

        private bool TryAppend(Point3d[] first, Point3d[] second, RadialLift firstLift, RadialLift secondLift, double endTime)
        {
            var spatial = new Point3d[firstLift.W.Length];
            var weights = new double[spatial.Length];
            var connect = _spatial.Count > 0;
            var scale = connect ? _weights[^1] / Center(firstLift.W[0]) : 1;
            for (var i = 0; i < spatial.Length; i++)
            {
                var w = firstLift.W[i];
                if (!(w.Low > 0))
                    return false;
                var point = new Point3d(origin.X + Center(firstLift.X[i] / w),
                    origin.Y + Center(firstLift.Y[i] / w), origin.Z + Center(firstLift.Z[i] / w));
                spatial[i] = connect && i == 0 ? _spatial[^1] : point;
                weights[i] = connect && i == 0 ? _weights[^1] : scale * Center(w);
                if (!spatial[i].IsFinite || !(weights[i] > 0 && double.IsFinite(weights[i])))
                    return false;
            }
            var firstBound = BoundRadialResidual(firstLift, spatial, weights, origin);
            var secondBound = BoundRadialResidual(secondLift, spatial, weights, origin);
            if (!(Math.Max(firstBound, secondBound) <= tolerance))
                return false;
            var skip = connect ? 1 : 0;
            _first.AddRange(first.AsSpan(skip));
            _second.AddRange(second.AsSpan(skip));
            _spatial.AddRange(spatial.AsSpan(skip));
            _weights.AddRange(weights.AsSpan(skip));
            _firstBound = Math.Max(_firstBound, firstBound);
            _secondBound = Math.Max(_secondBound, secondBound);
            _spatialDegree = spatial.Length - 1;
            _breaks.Add(endTime);
            return true;

            static double Center(Interval interval) => interval.Low + (interval.High - interval.Low) / 2;
        }
    }

    private static double TraceAngle(ParameterInterval angles, double fraction, bool turnAtStart, bool turnAtEnd)
    {
        // Vanishing angular speed regularizes square-root turns.
        var q = (turnAtStart, turnAtEnd) switch
        {
            (true, true) => .5 * (1 - Math.Cos(Math.PI * fraction)),
            (true, false) => fraction * fraction,
            (false, true) => fraction * (2 - fraction),
            _ => fraction,
        };
        return fraction == 1 ? angles.Max : Math.FusedMultiplyAdd(angles.Length, q, angles.Min);
    }
}
