// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCraft kernel-solidcore/src/iso.rs::FaceTrims.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    // Read knot spans and their coordinate turns. Pair crossings from all loops in
    // half-open order; this preserves the parity of holes and tangencies.
    private sealed class MinimumRadiusTrims
    {
        private const double MachineEpsilon = 2.2204460492503131e-16;
        private readonly Bounds2d _domain;
        private readonly double? _periodU;
        private readonly double? _periodV;
        private readonly CancellationToken _token;
        private readonly List<TrimSpan> _spans = [];

        internal MinimumRadiusTrims(Brep body, BrepFace face, Bounds2d domain, PeriodicSplineSurface3d? periodic,
            CancellationToken token)
        {
            _domain = domain;
            _periodU = periodic is { IsPeriodicU: true } ? periodic.DomainU.Length : null;
            _periodV = periodic is { IsPeriodicV: true } ? periodic.DomainV.Length : null;
            _token = token;
            foreach (var id in face.Loops)
            {
                token.ThrowIfCancellationRequested();
                var loop = body.GetLoop(id);
                Point2d? first = null;
                Point2d? last = null;
                for (var i = 0; i < loop.TrimCount; i++)
                {
                    token.ThrowIfCancellationRequested();
                    var trim = loop.GetTrim(i);
                    if (!trim.Edge.HasValue)
                        continue;
                    var curve = trim.ParameterCurve;
                    if (curve is null || !(curve.DomainEnd > curve.DomainStart))
                        throw new ArithmeticException("The face has an unreadable parameter curve.");
                    var spline = curve as BSplineCurve ??
                        BrepCurveGeometry.ReadExactAffineSpline(curve, new(curve.DomainStart, curve.DomainEnd))
                        ?? throw new NotSupportedException("The face trim has no exact spline representation.");
                    var stations = ReadStations(spline, trim.IsReversed);
                    var start = stations[0];
                    if (last is { } previous && previous != start.Uv)
                        AddGap(previous, start.Uv);
                    first ??= start.Uv;
                    for (var j = 1; j < stations.Length; j++)
                        _spans.Add(new(spline, stations[j - 1], stations[j]));
                    last = stations[^1].Uv;
                }
                if (first is { } startLoop && last is { } endLoop && startLoop != endLoop)
                    AddGap(endLoop, startLoop);
            }

            var loU = double.PositiveInfinity;
            var loV = double.PositiveInfinity;
            var hiU = double.NegativeInfinity;
            var hiV = double.NegativeInfinity;
            foreach (var span in _spans)
            {
                Include(span.Start.Uv);
                Include(span.End.Uv);
            }
            loU = Math.Max(loU, domain.Min.X);
            loV = Math.Max(loV, domain.Min.Y);
            hiU = Math.Min(hiU, domain.Max.X);
            hiV = Math.Min(hiV, domain.Max.Y);
            if (loU < hiU && loV < hiV && double.IsFinite(hiU - loU) && double.IsFinite(hiV - loV))
                Extent = new(loU, loV, hiU, hiV);

            void Include(Point2d uv)
            {
                loU = Math.Min(loU, uv.X);
                loV = Math.Min(loV, uv.Y);
                hiU = Math.Max(hiU, uv.X);
                hiV = Math.Max(hiV, uv.Y);
            }
        }

        internal Bounds2d? Extent { get; }

        private void AddGap(Point2d start, Point2d end) =>
            _spans.Add(new(null, new(0, start), new(1, end)));

        private Station[] ReadStations(BSplineCurve curve, bool reversed)
        {
            var parameters = CurveDirectionalEnds.ReadMonotoneBreaks(curve, _token);
            if (parameters.Length < 2)
                throw new ArithmeticException("The face trim has no finite curve interval.");
            if (reversed)
                Array.Reverse(parameters);
            var stations = new Station[parameters.Length];
            for (var i = 0; i < parameters.Length; i++)
            {
                _token.ThrowIfCancellationRequested();
                var parameter = parameters[i];
                var uv = ReadUv(curve, parameter);
                if (!uv.IsFinite)
                    throw new ArithmeticException("The face trim parameter curve has a nonfinite point.");
                stations[i] = new(parameter, uv);
            }
            return stations;
        }

        internal bool Contains(Point2d uv)
        {
            uv = new(Wrap(_domain.U, uv.X, _periodU), Wrap(_domain.V, uv.Y, _periodV));
            if (!uv.IsFinite || !_domain.Contains(uv))
                return false;
            return ContainsOnLine(true, uv.Y, uv.X) || ContainsOnLine(false, uv.X, uv.Y);

            bool ContainsOnLine(bool alongU, double held, double running)
            {
                try
                {
                    return Ranges(alongU, held).Any(range => range.Contains(running));
                }
                catch (ArithmeticException)
                {
                    return false;
                }
            }
        }

        private static double Wrap(ParameterInterval domain, double value, double? period)
        {
            if (period is not > 0)
                return value;
            var offset = (value - domain.Min) % period.Value;
            if (offset < 0)
                offset += period.Value;
            var wrapped = domain.Min + offset;
            return wrapped > domain.Max + 1e-12 ? wrapped - period.Value : wrapped;
        }

        internal List<ParameterInterval> Ranges(bool alongU, double fixedParameter)
        {
            var cuts = new List<double>();
            var intervals = new List<ParameterInterval>();
            foreach (var span in _spans)
            {
                _token.ThrowIfCancellationRequested();
                if (span.Crossing(alongU, fixedParameter) is { } crossing)
                    cuts.Add(crossing);
                else if (span.LiesOn(alongU, fixedParameter))
                    intervals.Add(new(Running(span.Start.Uv, alongU), Running(span.End.Uv, alongU)));
            }
            cuts.Sort();
            if (cuts.Count % 2 != 0)
                throw new ArithmeticException("The face trim loop has an unpaired isoparametric crossing.");
            for (var i = 1; i < cuts.Count; i += 2)
                intervals.Add(new(cuts[i - 1], cuts[i]));
            intervals.Sort((a, b) => a.Min.CompareTo(b.Min));

            var domain = alongU ? _domain.U : _domain.V;
            var ranges = new List<ParameterInterval>();
            foreach (var interval in intervals)
            {
                var lo = Math.Max(interval.Min, domain.Min);
                var hi = Math.Min(interval.Max, domain.Max);
                if (!(lo < hi))
                    continue;
                if (ranges.Count > 0 && lo - ranges[^1].Max <= 8 * MachineEpsilon * Math.Max(Math.Abs(lo), Math.Abs(ranges[^1].Max)))
                    ranges[^1] = new(ranges[^1].Min, Math.Max(ranges[^1].Max, hi));
                else
                    ranges.Add(new(lo, hi));
            }
            return ranges;
        }

        private readonly record struct Station(double Parameter, Point2d Uv);

        private readonly record struct TrimSpan(BSplineCurve? Curve, Station Start, Station End)
        {
            internal double? Crossing(bool alongU, double fixedParameter)
            {
                var start = Held(Start.Uv, alongU);
                var end = Held(End.Uv, alongU);
                if ((start > fixedParameter) == (end > fixedParameter))
                    return null;
                if (start == fixedParameter)
                    return Running(Start.Uv, alongU);
                if (end == fixedParameter)
                    return Running(End.Uv, alongU);
                if (Curve is null)
                {
                    var fraction = (fixedParameter - start) / (end - start);
                    var p = Running(Start.Uv, alongU);
                    var q = Running(End.Uv, alongU);
                    return p + fraction * (q - p);
                }

                var a = Start.Parameter;
                var b = End.Parameter;
                for (var i = 0; i < 80; i++)
                {
                    var mid = .5 * a + .5 * b;
                    if (mid == a || mid == b)
                        break;
                    var point = ReadUv(Curve, mid);
                    var coordinate = Held(point, alongU);
                    if (coordinate == fixedParameter)
                        return Running(point, alongU);
                    if ((coordinate > fixedParameter) == (start > fixedParameter))
                        a = mid;
                    else
                        b = mid;
                }
                return Running(ReadUv(Curve, .5 * a + .5 * b), alongU);
            }

            internal bool LiesOn(bool alongU, double fixedParameter)
            {
                if (Held(Start.Uv, alongU) != fixedParameter || Held(End.Uv, alongU) != fixedParameter)
                    return false;
                if (Curve is null)
                    return true;
                // On a turning subinterval the active original knot span, rather
                // than rounded extracted controls, decides exact coincidence.
                var span = SplineBasis.FindSpan(Curve.Knots, Curve.Degree,
                    Math.Min(Start.Parameter, End.Parameter), SplineKnotSide.Right);
                foreach (var control in Curve.ControlPoints.Slice(span - Curve.Degree, Curve.Degree + 1))
                    if ((alongU ? control.Y : control.X) != fixedParameter)
                        return false;
                return true;
            }
        }

        private static Point2d ReadUv(BSplineCurve curve, double parameter)
        {
            var point = curve.Evaluate(parameter);
            return new(point.X, point.Y);
        }

        private static double Running(Point2d uv, bool alongU) => alongU ? uv.X : uv.Y;
        private static double Held(Point2d uv, bool alongU) => alongU ? uv.Y : uv.X;
    }
}
