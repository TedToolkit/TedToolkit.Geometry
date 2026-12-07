// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Extends the local coincidence test of tangent_curves.rs to known coincident cells.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SplineContactSearch
    {
        private bool InsideCoincidence(SectionUvPair site)
        {
            if (coincidentCells is not { Length: > 0 })
                return false;
            foreach (var cell in coincidentCells)
                if (Interior(cell.FirstDomain, site.First) && Interior(cell.SecondDomain, site.Second))
                    return true;
            return false;
        }

        private CoincidenceStep ReadCoincidenceEntry(ContactStation from, ContactStation to, SplineContactTraceMode mode,
            double sign, out ContactStation boundary)
        {
            boundary = default;
            if (coincidentCells is not { Length: > 0 })
                return CoincidenceStep.Outside;
            SplineSurfaceOverlap? entered = null;
            var earliest = 1d;
            var fixedAxis = default(HeldCoordinate);
            foreach (var cell in coincidentCells)
            {
                if (!TryEnterCell(cell, from.Site, to.Site, out var fraction, out var hold) || fraction >= earliest)
                    continue;
                (earliest, fixedAxis, entered) = (fraction, hold, cell);
            }
            if (entered is not { } region)
                return CoincidenceStep.Outside;
            if (earliest == 0)
            {
                boundary = from;
                return CoincidenceStep.Boundary;
            }

            var guess = new SectionUvPair(Lerp(from.Site.First, to.Site.First, earliest), Lerp(from.Site.Second, to.Site.Second, earliest));
            guess = SetCoordinate(guess, fixedAxis);
            if (!TryCorrect(guess, new(mode, sign, Hold: fixedAxis), out var cut) || InsideCoincidence(cut.Site) ||
                !region.FirstDomain.Contains(cut.Site.First, Margin(region.FirstDomain)) ||
                !region.SecondDomain.Contains(cut.Site.Second, Margin(region.SecondDomain)))
                return CoincidenceStep.Unresolved;

            var chord = to.Point.OffsetFrom(from.Point);
            var approach = cut.Point.OffsetFrom(from.Point);
            if (approach.Dot(chord) < 0 || approach.Length > 2 * chord.Length + Tolerance)
                return CoincidenceStep.Unresolved;
            boundary = cut;
            return CoincidenceStep.Boundary;
        }

        private static bool TryEnterCell(SplineSurfaceOverlap cell, SectionUvPair a, SectionUvPair b, out double at, out HeldCoordinate hold)
        {
            var enter = 0d;
            var exit = 1d;
            var edge = default(HeldCoordinate);
            at = 0;
            hold = default;
            if (!Clip(0, cell.FirstDomain.U) || !Clip(1, cell.FirstDomain.V) ||
                !Clip(2, cell.SecondDomain.U) || !Clip(3, cell.SecondDomain.V))
                return false;
            var sample = double.Lerp(enter, exit, .5);
            if (!Interior(cell.FirstDomain, Lerp(a.First, b.First, sample)) ||
                !Interior(cell.SecondDomain, Lerp(a.Second, b.Second, sample)))
                return false;
            (at, hold) = (enter, edge);
            return true;

            bool Clip(int axis, ParameterInterval range)
            {
                var origin = Coordinate(a, axis);
                var delta = Coordinate(b, axis) - origin;
                if (delta == 0)
                    return origin > range.Min && origin < range.Max;
                var inward = delta > 0 ? range.Min : range.Max;
                var outward = delta > 0 ? range.Max : range.Min;
                var from = (inward - origin) / delta;
                if (from > enter)
                    (enter, edge) = (from, new(axis, inward));
                exit = Math.Min(exit, (outward - origin) / delta);
                return enter < exit;
            }
        }

        private bool FitAvoidsCoincidence(ContactFit fit)
        {
            if (coincidentCells is not { Length: > 0 })
                return true;
            var pending = new Stack<(ParameterInterval Interval, int Depth)>();
            for (var i = 1; i < fit.Stations.Length; i++)
                pending.Push((new(fit.Stations[i - 1], fit.Stations[i]), 0));
            var pieces = pending.Count;
            while (pending.TryPop(out var piece))
            {
                Cancellation.ThrowIfCancellationRequested();
                var range = piece.Interval;
                if (fit.FirstUv.TryGetCertifiedPieceBounds(range, out var a) && fit.SecondUv.TryGetCertifiedPieceBounds(range, out var b))
                {
                    if (!coincidentCells.Any(cell => MightEnter(cell.FirstDomain, a) && MightEnter(cell.SecondDomain, b)))
                        continue;
                    var ta = fit.FirstUv.Evaluate(range.Midpoint);
                    var tb = fit.SecondUv.Evaluate(range.Midpoint);
                    if (InsideCoincidence(new(new(ta.X, ta.Y), new(tb.X, tb.Y))))
                        return false;
                }
                // Subdivide until the two fitted UV hulls rule out the same overlap cell.
                var mid = range.Midpoint;
                if (piece.Depth >= 24 || pieces >= 32768 || !(range.Min < mid && mid < range.Max))
                    return false;
                pieces++;
                pending.Push((new(range.Min, mid), piece.Depth + 1));
                pending.Push((new(mid, range.Max), piece.Depth + 1));
            }
            return true;
        }

        private static double Margin(Bounds2d domain) => AngularRoundoff * Math.Max(1, domain.MaximumLength + domain.MaximumMagnitude);

        private static bool Interior(Bounds2d domain, Point2d point)
        {
            var margin = Margin(domain);
            return point.X > domain.U.Min + margin && point.X < domain.U.Max - margin &&
                point.Y > domain.V.Min + margin && point.Y < domain.V.Max - margin;
        }

        private static bool MightEnter(Bounds2d domain, Bounds3d enclosure)
        {
            var margin = Margin(domain);
            return enclosure.Max.X > domain.U.Min + margin && enclosure.Min.X < domain.U.Max - margin &&
                enclosure.Max.Y > domain.V.Min + margin && enclosure.Min.Y < domain.V.Max - margin;
        }

        private static Point2d Lerp(Point2d a, Point2d b, double fraction) => new(double.Lerp(a.X, b.X, fraction), double.Lerp(a.Y, b.Y, fraction));

        private enum CoincidenceStep { Outside, Boundary, Unresolved }
    }
}
