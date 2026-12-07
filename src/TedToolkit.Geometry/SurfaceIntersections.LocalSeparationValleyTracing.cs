// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts directional placement and clipping of tangent sweeps from ssi/src/trace2d.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SplinePairSection
    {
        private bool TryEmitLocalValley(BezierSectionPatch a, BezierSectionPatch b, SplineLocalSeparationField field,
            LocalValleyBounds bounds, SplineImplicitSection valley, Vector3d direction, double speed, double resolution,
            CancellationToken cancellationToken)
        {
            return TryEmitLocalValleyBranch(a, b, field, valley.SweepInterval, speed, resolution, true, Read,
                (x, y) => bounds.EncloseRoots(x.Parameters.First, y.Parameters.First), cancellationToken);

            bool Read(double station, out ValleyPoint result)
            {
                result = default;
                if (!TryReadLocalValleyStation(a.Surface, b.Surface, field.Series, bounds, valley, direction, station,
                        cancellationToken, out var uv, out var sample) || Math.Abs(sample.Hit.LineParameter) > tolerance / 8)
                    return false;
                var point = a.Surface.EvaluateContinuedEndSpans(uv.X, uv.Y, 0, [], SplineKnotSide.Right, SplineKnotSide.Right);
                result = new(station, new(uv, sample.Hit.Parameters), point, uv);
                return true;
            }
        }

        private delegate bool ReadValleyPoint(double station, out ValleyPoint result);

        private bool TryEmitLocalValleyBranch(BezierSectionPatch a, BezierSectionPatch b, SplineLocalSeparationField field,
            ParameterInterval sweepRange, double speed, double resolution, bool tangent, ReadValleyPoint read,
            Func<ValleyPoint, ValleyPoint, Bounds2d> enclose, CancellationToken cancellationToken)
        {
            if (!read(sweepRange.Min, out var start) || !read(sweepRange.Max, out var end))
                return false;
            var pending = new List<SplineSectionDraft>();
            var work = new Stack<(ValleyPoint Start, ValleyPoint End)>();
            work.Push((start, end));
            var budget = 2048;
            while (work.TryPop(out var span))
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (--budget == 0)
                    return false;
                var first = enclose(span.Start, span.End);
                if (TargetBoxesApart(first))
                    continue;
                var second = ReadLocalTargetBounds(field, first);
                if (TargetBoxesApart(second))
                    continue;

                var halfway = double.Lerp(span.Start.Station, span.End.Station, .5);
                if (!read(halfway, out var middle))
                    return false;
                var chord = span.End.Point.OffsetFrom(span.Start.Point);
                var sag = middle.Point.OffsetFrom(span.Start.Point.Along(chord, .5)).Length;
                if (span.Start.Inside && middle.Inside && span.End.Inside && FitsChart(first) && FitsChart(second) &&
                    sag <= tolerance / 8)
                {
                    if (!Append(span.Start, middle, span.End))
                        return false;
                    continue;
                }
                if ((span.End.Station - span.Start.Station) * speed <= resolution / 8)
                {
                    if (!TryClip(span.Start, middle) || !TryClip(middle, span.End))
                        return false;
                    continue;
                }
                work.Push((middle, span.End));
                work.Push((span.Start, middle));
            }
            AppendRuns();
            return true;

            void AppendRuns()
            {
                var from = 0;
                while (from < pending.Count)
                {
                    var to = from + 1;
                    while (to < pending.Count && Math.Abs(pending[to].Range.Min - pending[to - 1].Range.Max) <= 1e-10)
                        to++;
                    var first = pending[from];
                    var last = pending[to - 1];
                    var samples = new List<SectionUvPair> { first.Start };
                    for (var i = from; i < to; i++)
                    {
                        samples.Add(pending[i].Middle);
                        samples.Add(pending[i].End);
                    }
                    var range = new ParameterInterval(first.Range.Min, last.Range.Max);
                    _segments.Add(new(first.Start, samples[samples.Count / 2], last.End, first.StartPoint, last.EndPoint,
                        range, t => ReadFraction(t, range, first.Start, last.End), IsTangent: tangent, Samples: samples.ToArray()));
                    from = to;
                }
            }

            bool TryClip(ValleyPoint low, ValleyPoint high)
            {
                if (!low.Inside && !high.Inside)
                    return true;
                if (low.Inside != high.Inside)
                {
                    var from = low.Station;
                    var to = high.Station;
                    var inside = low.Inside ? low : high;
                    for (var i = 0; i < 55; i++)
                    {
                        var station = double.Lerp(from, to, .5);
                        if (!(station > from && station < to))
                            break;
                        if (!read(station, out var candidate))
                            return false;
                        if (candidate.Inside)
                            inside = candidate;
                        if (candidate.Inside == low.Inside)
                            from = station;
                        else
                            to = station;
                    }
                    if (low.Inside)
                        high = inside;
                    else
                        low = inside;
                }
                return high.Station <= low.Station || read(double.Lerp(low.Station, high.Station, .5), out var mid) &&
                    Append(low, mid, high);
            }

            bool Append(ValleyPoint low, ValleyPoint mid, ValleyPoint high)
            {
                if (!TryBound(low, out var from) || !TryBound(mid, out var middle) || !TryBound(high, out var to))
                    return false;
                if (low.Point.OffsetFrom(high.Point).Length <= tolerance * 1e-6)
                    return true;
                var range = new ParameterInterval(low.Station, high.Station);
                pending.Add(new(from, middle, to, low.Point, high.Point, range,
                    t => ReadFraction(t, range, from, to), IsTangent: tangent));
                return true;
            }

            SectionUvPair ReadFraction(double fraction, ParameterInterval range, SectionUvPair from, SectionUvPair to)
            {
                if (fraction == 0)
                    return from;
                if (fraction == 1)
                    return to;
                if (read(range.Evaluate(fraction), out var at) && TryBound(at, out var located))
                    return located;
                throw new ArithmeticException("A valley sweep witness could not be placed inside both charts.");
            }

            bool TryBound(ValleyPoint input, out SectionUvPair result)
            {
                result = default;
                if (!input.Inside)
                    return false;
                var uv = UnitSquare.Clamp(input.Parameters.First);
                var st = UnitSquare.Clamp(input.Parameters.Second);
                if (a.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(b.Surface.Evaluate(st.X, st.Y)).Length > tolerance / 8)
                    return false;
                result = new(a.ToInput(uv), b.ToInput(st));
                return true;
            }

            static bool FitsChart(Bounds2d range) =>
                UnitSquare.Contains(range.Min, 1e-8) && UnitSquare.Contains(range.Max, 1e-8);
        }

        private static bool TryReadLocalValleyStation(BSplineSurface a, BSplineSurface b, SplineSeparationSeries series,
            LocalValleyBounds bounds, SplineImplicitSection valley, Vector3d direction, double station,
            CancellationToken cancellationToken, out Point2d uv, out DirectionalStationary sample)
        {
            uv = valley.Evaluate(station);
            sample = default;
            var lo = bounds.Across.Min;
            var hi = bounds.Across.Max;
            var index = bounds.AcrossU ? uv.X : uv.Y;
            var s = Math.Clamp((uv.X - LocalWindow.Min.X) / LocalWindow.Width, 0, 1);
            var t = Math.Clamp((uv.Y - LocalWindow.Min.Y) / LocalWindow.Height, 0, 1);
            var seed = new Point2d(series.SecondU.Evaluate(s, t), series.SecondV.Evaluate(s, t));
            var distance = series.Distance.Evaluate(s, t);
            for (var step = 0; step < 48; step++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                uv = bounds.AcrossU ? new(index, station) : new(station, index);
                if (!TryReadDirectionalStationary(a, b, direction, uv, seed, distance, out sample))
                    return false;
                var slope = bounds.AcrossU ? sample.Gradient.X : sample.Gradient.Y;
                var at = bounds.Sign * slope;
                if (Math.Abs(at) <= bounds.Minimum * 1e-10 || hi - lo < 1e-10)
                    return true;
                if (at < 0)
                    lo = index;
                else
                    hi = index;
                var curvature = bounds.AcrossU ? sample.Hessian.U : sample.Hessian.V;
                var next = index - slope / curvature;
                index = next > lo && next < hi ? next : double.Lerp(lo, hi, .5);
                (seed, distance) = (sample.Hit.Parameters, sample.Hit.LineParameter);
            }
            return false;
        }

        private readonly record struct ValleyPoint(double Station, SectionUvPair Parameters, Point3d Point, Point2d Minimum)
        {
            internal bool Inside =>
                UnitSquare.Contains(Parameters.First, 1e-9) && UnitSquare.Contains(Parameters.Second, 1e-9);
        }
    }
}
