// Adapts SolidCore's continuation of a B-spline fillet law and clipping against an end face. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryFitBoxRound(Frame3d frame, Vector3d size, ReadOnlySpan<RadiusBezierSpan> input,
        double tolerance, [NotNullWhen(true)] out BSplineSurface? surface, out SplineRoundEnd? start, out SplineRoundEnd? end)
    {
        surface = null;
        start = end = null;
        var length = size.Z;
        var startRate = input[0].Derivative.Start;
        var endRate = input[^1].Derivative.End;
        // Fit in box coordinates so the cut and the two supporting sides have exact plane equations.
        var splitTolerance = BoxRoundFitTolerance(frame, size, startRate != 0 || endRate != 0, tolerance);
        if (!(splitTolerance > 0))
            return false;

        var spans = new List<RadiusBezierSpan>(input.Length + 2);
        var clearance = Math.Min(size.X, size.Y) - tolerance;
        if (startRate > 0)
        {
            if (!TryContinueRadius(input[0], length, clearance, splitTolerance, true, out var extension))
                return false;
            if (extension is { } first)
                spans.Add(first);
        }
        foreach (var span in input)
            spans.Add(span);
        if (endRate < 0)
        {
            if (!TryContinueRadius(input[^1], length, clearance, splitTolerance, false, out var extension))
                return false;
            if (extension is { } last)
                spans.Add(last);
        }

        var fit = new CubicEnvelopeFit(default, new(0, 0, 1), new(0, 1, 0), new(1, 0, 0), 1, splitTolerance);
        if (!fit.TryBuild(spans.ToArray(), length, out var patch))
            return false;
        return TryTrimRadiusLawBox(frame, patch.Surface, length, startRate, endRate, splitTolerance, out surface, out start, out end);
    }

    private static double BoxRoundFitTolerance(Frame3d frame, Vector3d size, bool fitTrims, double tolerance)
    {
        var roundoff = 128 * (Math.BitIncrement(1) - 1) * (frame.Origin.MaximumMagnitude + size.Length);
        var available = tolerance - roundoff;
        return fitTrims ? available * .5 : available;
    }

    private static bool TryTrimRadiusLawBox(Frame3d frame, BSplineSurface local, double length, double startRate, double endRate,
        double splitTolerance, [NotNullWhen(true)] out BSplineSurface? surface, out SplineRoundEnd? start, out SplineRoundEnd? end)
    {
        surface = null;
        start = end = null;
        if (startRate != 0 && !new BoxRoundEndFit(local, 0, splitTolerance).TryBuild(frame, out start))
            return false;
        if (endRate != 0 && !new BoxRoundEndFit(local, length, splitTolerance).TryBuild(frame, out end))
            return false;

        var points = local.ControlPoints.ToArray();
        for (var i = 0; i < points.Length; i++)
            points[i] = frame.ToWorld(points[i]);
        surface = new(local.DegreeU, local.DegreeV, points, local.KnotsU, local.KnotsV, local.Weights);
        return true;
    }

    private static bool TryFinishRadiusLawBox(Brep body, Frame3d frame, Vector3d size, Span<BrepFaceId> faces, double tolerance,
        double startRadius, double endRadius, BSplineSurface surface, SplineRoundEnd? firstEnd, SplineRoundEnd? lastEnd,
        [NotNullWhen(true)] out Brep? rounded)
    {
        var result = BrepPrimitives.CreateMixedBoxRounds(frame, size, [4, 0, 0, 0, 4, 0, 0, 0],
            [startRadius, 0, 0, 0, endRadius, 0, 0, 0], tolerance, surface,
            varyingStart: firstEnd, varyingEnd: lastEnd);
        rounded = null;
        if (!result.IsManifoldSolid || result.Faces.Length != 7)
            return false;
        rounded = CopyRoundBoxMassAttributes(body, result, frame, size, faces, tolerance);
        return true;
    }

    private static bool TryContinueRadius(RadiusBezierSpan span, double length, double clearance,
        double trimTolerance, bool atStart, out RadiusBezierSpan? extension, double opening = 1)
    {
        extension = null;
        var width = span.End - span.Start;
        var (d0, d1, d2) = span.Derivative;
        var radius = atStart ? span.Law.Start : span.Law.End;
        var slope = atStart ? d0 : d2;
        var acceleration = 2 * (atStart ? d1 - d0 : d2 - d1) / width;
        var jerk = 2 * ((d2 - d1) - (d1 - d0)) / width / width;
        var at = atStart ? span.Start : span.End;
        var sign = atStart ? -1 : 1;
        var shift = RoundCapAxialShift(radius, slope / length, opening) * -sign;
        // The paired trim still has to pass the geometric gap bound when the
        // fitted surface ends within the trim tolerance of the cutting plane.
        if (shift <= trimTolerance / 4)
            return true;
        var step = shift / length;
        for (var attempt = 0; attempt < 12; attempt++, step *= 2)
        {
            var outside = at + sign * step;
            var t = outside - at;
            if (!(sign * t > 0 && double.IsFinite(t)))
                return false;
            var r = radius + t * (slope + t * (acceleration / 2 + t * jerk / 6));
            var k = slope + t * (acceleration + t * jerk / 2);
            var lo = Math.Min(at, outside);
            var hi = Math.Max(at, outside);
            var r0 = atStart ? r : radius;
            var r1 = atStart ? radius : r;
            var k0 = atStart ? k : slope;
            var k1 = atStart ? slope : k;
            var law = new CubicRadiusLaw(r0, r0 + (hi - lo) * k0 / 3, r1 - (hi - lo) * k1 / 3, r1);
            if (!(law.Minimum > 0 && law.Maximum < clearance))
                return false;
            if (sign * (t * length + RoundCapAxialShift(r, k / length, opening)) < 0)
                continue;
            var middle = slope + t * acceleration / 2;
            extension = new RadiusBezierSpan(lo, hi, law, (k0, middle, k1));
            return true;
        }
        return false;
    }

    private static double RoundCapAxialShift(double radius, double slope, double opening)
    {
        var shape = (2 - opening) / opening;
        var weight = Math.Sqrt(opening / (2 * (1 + shape * slope * slope)));
        return shape * radius * slope * weight / (1 + weight);
    }

    private sealed class BoxRoundEndFit(BSplineSurface surface, double cap, double tolerance)
    {
        private const int MaximumDepth = 12;
        private readonly double[] _stations = surface.KnotsU.ToArray().Distinct().ToArray();
        private readonly List<double> _breaks = [0];
        private readonly List<Point3d> _spatial = [];
        private readonly List<Point3d> _parameter = [];

        public bool TryBuild(Frame3d frame, out SplineRoundEnd? result)
        {
            result = null;
            var middle = StationAt(.5, _stations[0], _stations[^1]);
            var cuts = new SortedDictionary<double, double> { [0] = cap, [.5] = middle, [1] = cap };
            foreach (var knot in _stations)
            {
                if (!(Math.Min(cap, middle) < knot && knot < Math.Max(cap, middle)))
                    continue;
                var along = Bisect(0, .5, across => surface.Evaluate(knot, across).Z - cap);
                if (along > 0 && along < .5)
                {
                    cuts[along] = knot;
                    cuts[1 - along] = knot;
                }
            }
            var breaks = cuts.ToArray();
            for (var i = 1; i < breaks.Length; i++)
            {
                var (a, u0) = breaks[i - 1];
                var (b, u1) = breaks[i];
                var station = StationAt((a + b) * .5, _stations[0], _stations[^1]);
                var index = Array.BinarySearch(_stations, station);
                index = Math.Clamp(index < 0 ? ~index - 1 : index, 0, _stations.Length - 2);
                if (!Append(a, b, Sample(a, index, u0), Sample(b, index, u1), index, 0))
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
            var edge = new BSplineCurve(3, _spatial.ConvertAll(point => frame.ToWorld(point)).ToArray(), knots);
            var trim = new BSplineCurve(3, _parameter.ToArray(), knots);
            result = new(edge, trim);
            return true;
        }

        private bool Append(double a, double b, SectionSample start, SectionSample end, int span, int depth)
        {
            var width = b - a;
            var lo = _stations[span];
            var hi = _stations[span + 1];
            // Keep the entire UV span in one surface polynomial for the residual enclosure.
            double[] u = [start.Station, Math.Clamp(start.Station + width * start.StationRate / 3, lo, hi),
                Math.Clamp(end.Station - width * end.StationRate / 3, lo, hi), end.Station];
            Point3d[] points = [start.Point, start.Point.Along(start.Tangent, width / 3),
                end.Point.Along(end.Tangent, -width / 3), end.Point];
            ReadOnlySpan<double> v = [a, a + width / 3, b - width / 3, b];
            if (_spatial.Count > 0)
            {
                u[0] = _parameter[^1].Y;
                points[0] = _spatial[^1];
            }
            if (u[0] >= lo && u[0] <= hi && BoundGap(surface, cap, lo, hi, u, v, points, span) <= tolerance)
            {
                for (var i = _spatial.Count == 0 ? 0 : 1; i < 4; i++)
                {
                    _spatial.Add(points[i]);
                    // The box wall swaps the envelope's axes so the face normal is outward.
                    _parameter.Add(new(v[i], u[i], 0));
                }
                _breaks.Add(b);
                return true;
            }
            var mid = a + width / 2;
            if (depth == MaximumDepth || !(a < mid && mid < b))
                return false;
            var sample = Sample(mid, span);
            return Append(a, mid, start, sample, span, depth + 1) && Append(mid, b, sample, end, span, depth + 1);
        }

        private SectionSample Sample(double across, int span, double? knownStation = null)
        {
            var lo = _stations[span];
            var hi = _stations[span + 1];
            var station = knownStation is { } u ? Math.Clamp(u, lo, hi) : StationAt(across, lo, hi);
            var (point, du, dv) = surface.EvaluateWithDerivatives(station, across,
                station == hi ? SplineKnotSide.Left : SplineKnotSide.Right, SplineKnotSide.Right);
            var rate = -dv.Z / du.Z;
            var tangent = dv.Add(du.Scale(rate));
            return new(station, rate, new(point.X, point.Y, cap), new(tangent.X, tangent.Y, 0));
        }

        private double StationAt(double across, double lo, double hi)
        {
            if (across is 0 or 1)
                return Math.Clamp(cap, lo, hi);
            return Bisect(lo, hi, station => surface.Evaluate(station, across).Z - cap);
        }

        internal static double Bisect(double lo, double hi, Func<double, double> residual)
        {
            var left = residual(lo);
            var right = residual(hi);
            var sign = Math.Sign(right - left);
            if (sign * left >= 0)
                return lo;
            if (sign * right <= 0)
                return hi;

            for (var i = 0; i < 64; i++)
            {
                var mid = lo + (hi - lo) * .5;
                if (mid == lo || mid == hi)
                    break;
                var value = residual(mid);
                if (value == 0)
                    return mid;
                if (sign * value < 0)
                    lo = mid;
                else
                    hi = mid;
            }
            return lo + (hi - lo) * .5;
        }

        internal static double BoundGap(BSplineSurface surface, double referenceStation, double lo, double hi,
            double[] u, ReadOnlySpan<double> v, Point3d[] points, int span)
        {
            var normalized = Array.ConvertAll(u, x => ((RoundedInterval)x - lo) / ((RoundedInterval)hi - lo));
            var degree = surface.DegreeU;
            // The curve's across parameter is affine on each Hermite span.
            // Use its stored Bernstein controls to include coordinate rounding in the bound.
            var across = new RoundedInterval[v.Length];
            var complement = new RoundedInterval[v.Length];
            for (var i = 0; i < v.Length; i++)
            {
                across[i] = v[i];
                complement[i] = 1 - across[i];
            }
            var right = Product(across, across);
            var left = Product(complement, complement);
            var middle = Product(across, complement);
            for (var i = 0; i < middle.Length; i++)
                middle[i] *= 2;

            RoundedInterval[][] basis = [left, middle, right];
            var weight = new RoundedInterval[3 * degree + 7];
            var nx = new RoundedInterval[weight.Length];
            var ny = new RoundedInterval[weight.Length];
            var nz = new RoundedInterval[weight.Length];
            var x = new RoundedInterval[degree + 1];
            var y = new RoundedInterval[x.Length];
            var z = new RoundedInterval[x.Length];
            var w = new RoundedInterval[x.Length];
            // Both rails can contribute to both transverse coordinates on an oblique support.
            for (var column = 0; column < basis.Length; column++)
            {
                for (var i = 0; i <= degree; i++)
                {
                    var index = 3 * (span * degree + i) + column;
                    var point = surface.ControlPoints[index];
                    w[i] = surface.Weights[index];
                    x[i] = w[i] * point.X;
                    y[i] = w[i] * point.Y;
                    z[i] = w[i] * ((RoundedInterval)point.Z - referenceStation);
                }
                Accumulate(weight, w, basis[column]);
                Accumulate(nx, x, basis[column]);
                Accumulate(ny, y, basis[column]);
                Accumulate(nz, z, basis[column]);
            }
            var floor = weight.Min(value => value.Low);
            if (!(floor > 0))
                return double.PositiveInfinity;
            var dx = Subtract(Elevate(nx, 3), Product(weight, Array.ConvertAll(points, point => (RoundedInterval)point.X)));
            var dy = Subtract(Elevate(ny, 3), Product(weight, Array.ConvertAll(points, point => (RoundedInterval)point.Y)));
            var dz = Subtract(Elevate(nz, 3), Product(weight, Array.ConvertAll(points, point => (RoundedInterval)point.Z - referenceStation)));
            var bx = (RoundedInterval)dx.Max(value => value.Magnitude) / floor;
            var by = (RoundedInterval)dy.Max(value => value.Magnitude) / floor;
            var bz = (RoundedInterval)dz.Max(value => value.Magnitude) / floor;
            return Math.BitIncrement(Math.Sqrt((bx.Square() + by.Square() + bz.Square()).High));

            void Accumulate(RoundedInterval[] sum, RoundedInterval[] controls, RoundedInterval[] acrossBasis)
            {
                if (controls.AsSpan().IndexOfAnyExcept(default(RoundedInterval)) >= 0)
                    AddInPlace(sum, Product(acrossBasis, Compose(controls, normalized)));
            }
        }

        private static RoundedInterval[] Compose(RoundedInterval[] controls, RoundedInterval[] parameter)
        {
            var complement = Array.ConvertAll(parameter, value => 1 - value);
            var levels = Array.ConvertAll(controls, value => new[] { value });
            for (var count = levels.Length - 1; count > 0; count--)
                for (var i = 0; i < count; i++)
                    levels[i] = AddInPlace(Product(complement, levels[i]), Product(parameter, levels[i + 1]));
            return levels[0];
        }

        private static RoundedInterval[] Elevate(RoundedInterval[] source, int extra)
        {
            var ones = new RoundedInterval[extra + 1];
            ones.AsSpan().Fill(1);
            return Product(source, ones);
        }

        private static RoundedInterval[] Product(ReadOnlySpan<RoundedInterval> a, ReadOnlySpan<RoundedInterval> b) =>
            CubicEnvelopeFit.EncloseProduct(a, b);

        private static RoundedInterval[] AddInPlace(RoundedInterval[] a, RoundedInterval[] b)
        {
            for (var i = 0; i < a.Length; i++)
                a[i] += b[i];
            return a;
        }

        private static RoundedInterval[] Subtract(RoundedInterval[] a, RoundedInterval[] b)
        {
            for (var i = 0; i < a.Length; i++)
                a[i] -= b[i];
            return a;
        }

        private readonly record struct SectionSample(double Station, double StationRate, Point3d Point, Vector3d Tangent);
    }
}
