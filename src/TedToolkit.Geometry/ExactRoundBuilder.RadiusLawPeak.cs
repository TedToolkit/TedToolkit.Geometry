// Adapts the band crossing at a law peak in SolidCore's blend law-corner construction. See NOTICE.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed class RadiusPeakFit(BSplineSurface before, BSplineSurface after, double corner, double tolerance)
    {
        private readonly TrimTrack _before = new(before);
        private readonly TrimTrack _after = new(after);
        private readonly Dictionary<double, PeakSample> _samples = [];
        private readonly List<double> _breaks = [0];
        private readonly List<Point3d> _spatial = [];
        private readonly double _rootTolerance = Math.Min(tolerance / 128,
            128 * (Math.BitIncrement(1) - 1) * (1 + Math.Abs(corner)));

        public bool TryBuild(out SplineRoundEnd first, out SplineRoundEnd last)
        {
            first = last = default;
            var middle = Sample(.5);
            var cuts = new SortedDictionary<double, (double? Before, double? After)>
            {
                [0] = (corner, corner),
                [.5] = (middle.Before.Station, middle.After.Station),
                [1] = (corner, corner)
            };
            AddCuts(_before, middle.Before.Station, true, cuts);
            AddCuts(_after, middle.After.Station, false, cuts);
            var intervals = cuts.ToArray();
            for (var i = 1; i < intervals.Length; i++)
            {
                var (a, start) = intervals[i - 1];
                var (b, end) = intervals[i];
                var mid = Sample(a + (b - a) / 2);
                var spans = (_before.FindSpan(mid.Before.Station), _after.FindSpan(mid.After.Station));
                if (!Append(a, b, Sample(a).AtKnots(start), Sample(b).AtKnots(end), spans, 0))
                    return false;
            }
            var knots = new double[_spatial.Count + 4];
            var offset = 0;
            for (var i = 0; i < _breaks.Count; i++)
            {
                var count = i == 0 || i == _breaks.Count - 1 ? 4 : 3;
                knots.AsSpan(offset, count).Fill(_breaks[i]);
                offset += count;
            }
            var edge = new BSplineCurve(3, _spatial.ToArray(), knots);
            first = new(edge, _before.ToCurve(knots));
            last = new(edge, _after.ToCurve(knots));
            return true;
        }

        private void AddCuts(TrimTrack track, double middle, bool beforeSide,
            SortedDictionary<double, (double? Before, double? After)> cuts)
        {
            foreach (var knot in track.Knots)
            {
                if (!(Math.Min(corner, middle) < knot && knot < Math.Max(corner, middle)))
                    continue;
                var at = BoxRoundEndFit.Bisect(0, .5, v =>
                {
                    var point = Sample(v);
                    return (beforeSide ? point.Before.Station : point.After.Station) - knot;
                });
                if (at > 0 && at < .5)
                {
                    Insert(at);
                    Insert(1 - at);
                }

                void Insert(double parameter)
                {
                    var found = cuts.GetValueOrDefault(parameter);
                    cuts[parameter] = beforeSide ? (knot, found.After) : (found.Before, knot);
                }
            }
        }

        private bool Append(double a, double b, PeakSample start, PeakSample end, (int Before, int After) spans, int depth)
        {
            var width = b - a;
            var step = width / 3;
            double[] v = [a, a + step, b - step, b];
            var u0 = _before.MakeControls(start.Before, end.Before, step, spans.Before);
            var u1 = _after.MakeControls(start.After, end.After, step, spans.After);
            Point3d[] points = [_spatial.Count == 0 ? start.Point : _spatial[^1],
                start.Point.Along(start.Tangent, step), end.Point.Along(end.Tangent, -step), end.Point];
            if (_before.Fits(u0, v, points, spans.Before, corner, tolerance) &&
                _after.Fits(u1, v, points, spans.After, corner, tolerance))
            {
                var skip = _spatial.Count == 0 ? 0 : 1;
                _spatial.AddRange(points.AsSpan(skip));
                _before.Append(v, u0, skip);
                _after.Append(v, u1, skip);
                _breaks.Add(b);
                return true;
            }
            var mid = a + width / 2;
            if (depth == 12 || !(a < mid && mid < b))
                return false;
            var middle = Sample(mid);
            return Append(a, mid, start, middle, spans, depth + 1) &&
                   Append(mid, b, middle, end, spans, depth + 1);
        }

        private PeakSample Sample(double v)
        {
            if (_samples.TryGetValue(v, out var stored))
                return stored;
            var (one, two) = v is 0 or 1 ? (corner, corner) : FindCrossing(v);
            var (p, pu, pv) = before.EvaluateWithDerivatives(one, v);
            var (q, qu, qv) = after.EvaluateWithDerivatives(two, v);
            if (!(q.OffsetFrom(p).Length <= _rootTolerance) || !TryRates(pu, qu, qv.Subtract(pv), out var du0, out var du1))
                throw new ArithmeticException("The radius-peak intersection has no resolved transverse crossing.");
            var first = pv.Add(pu.Scale(du0));
            var last = qv.Add(qu.Scale(du1));
            var sample = new PeakSample(p.Along(q.OffsetFrom(p), .5), first.Add(last).Scale(.5), new(one, du0), new(two, du1));
            _samples.Add(v, sample);
            return sample;
        }

        private (double Before, double After) FindCrossing(double v)
        {
            var lo = before.DomainU.Start;
            var hi = after.DomainU.End;
            var a = corner;
            var b = corner;
            for (var iteration = 0; iteration < 16; iteration++)
            {
                var (p, u0, _) = before.EvaluateWithDerivatives(a, v);
                var (q, u1, _) = after.EvaluateWithDerivatives(b, v);
                var difference = q.OffsetFrom(p);
                if (difference.Length <= _rootTolerance)
                    return (a, b);
                if (!TryRates(u0, u1, difference, out var da, out var db))
                    break;
                var nextA = a + da;
                var nextB = b + db;
                if (!(lo <= nextA && nextA <= corner && corner <= nextB && nextB <= hi))
                    break;
                a = nextA;
                b = nextB;
            }

            // The envelope fitter bounds axial progress. Search the common axial
            // interval when the coupled tangent step leaves its two station ranges.
            var curve0 = before.CreateIsoCurveAtV(v);
            var curve1 = after.CreateIsoCurveAtV(v);
            var z0 = Math.Max(curve0.Evaluate(lo).Z, curve1.Evaluate(corner).Z);
            var z1 = Math.Min(curve0.Evaluate(corner).Z, curve1.Evaluate(hi).Z);
            if (!(z0 <= z1 && RadialDifference(z0) <= _rootTolerance && RadialDifference(z1) >= -_rootTolerance))
                throw new ArithmeticException("The adjacent fillet envelopes have no bracketed crossing.");
            var z = BoxRoundEndFit.Bisect(z0, z1, RadialDifference);
            return (Station(curve0, z), Station(curve1, z));

            double RadialDifference(double position)
            {
                var p = curve0.Evaluate(Station(curve0, position));
                var q = curve1.Evaluate(Station(curve1, position));
                return (p.X + p.Y) - (q.X + q.Y);
            }

            static double Station(BSplineCurve curve, double z) => BoxRoundEndFit.Bisect(curve.DomainStart, curve.DomainEnd,
                t => curve.Evaluate(t).Z - z);
        }

        private static bool TryRates(Vector3d first, Vector3d last, Vector3d target, out double a, out double b)
        {
            a = b = 0;
            // At the same across parameter both points lie on the same (X,Y) ray.
            // Solve equality in radius from the edge and in axial position.
            var left = first.X + first.Y;
            var right = last.X + last.Y;
            var radial = target.X + target.Y;
            var determinant = left * last.Z - right * first.Z;
            if (!(first.Z > 0 && last.Z > 0 && determinant > 1e-12 * first.Z * last.Z))
                return false;
            a = (last.Z * radial - right * target.Z) / determinant;
            b = (first.Z * radial - left * target.Z) / determinant;
            return double.IsFinite(a) && double.IsFinite(b);
        }

        private readonly record struct StationJet(double Station, double Rate);

        private readonly record struct PeakSample(Point3d Point, Vector3d Tangent, StationJet Before, StationJet After)
        {
            public PeakSample AtKnots((double? Before, double? After) cuts) => this with
            {
                Before = Before with { Station = cuts.Before ?? Before.Station },
                After = After with { Station = cuts.After ?? After.Station }
            };
        }

        private sealed class TrimTrack(BSplineSurface surface)
        {
            private readonly List<Point3d> _controls = [];
            internal double[] Knots { get; } = surface.KnotsU.ToArray().Distinct().ToArray();

            public int FindSpan(double station)
            {
                var index = Array.BinarySearch(Knots, station);
                return Math.Clamp(index < 0 ? ~index - 1 : index, 0, Knots.Length - 2);
            }

            public double[] MakeControls(StationJet start, StationJet end, double step, int span)
            {
                var lo = Knots[span];
                var hi = Knots[span + 1];
                return [_controls.Count == 0 ? start.Station : _controls[^1].Y,
                    Math.Clamp(start.Station + step * start.Rate, lo, hi),
                    Math.Clamp(end.Station - step * end.Rate, lo, hi), end.Station];
            }

            public bool Fits(double[] u, double[] v, Point3d[] points, int span, double corner, double tolerance)
            {
                var lo = Knots[span];
                var hi = Knots[span + 1];
                return u.All(station => lo <= station && station <= hi) &&
                    BoxRoundEndFit.BoundGap(surface, corner, lo, hi, u, v, points, span) <= tolerance;
            }

            public void Append(double[] v, double[] u, int skip)
            {
                for (var i = skip; i < v.Length; i++)
                    _controls.Add(new(v[i], u[i], 0));
            }

            public BSplineCurve ToCurve(double[] knots) => new(3, _controls.ToArray(), knots);
        }
    }
}
