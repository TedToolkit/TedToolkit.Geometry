// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts anchor_rail_to_curves in solidcore/src/sweep/loft_rails.rs.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    private sealed class SpatialRailAnchorSearch
    {
        private const int SectionSamples = 64;
        private const int RailSubdivisions = 16;
        private const double Golden = .6180339887498949;

        private readonly BSplineCurve[] _section;
        private readonly LineSegment3d[] _chords;
        private readonly Bounds3d _bounds;
        private readonly double _largestStep;

        internal SpatialRailAnchorSearch(BSplineCurve[] section, CancellationToken token)
        {
            _section = section;
            _bounds = RailProfileBounds(section);
            _chords = new LineSegment3d[section.Length * SectionSamples];
            var index = 0;
            foreach (var curve in section)
            {
                token.ThrowIfCancellationRequested();
                var before = curve.Evaluate(curve.DomainStart);
                for (var i = 1; i <= SectionSamples; i++)
                {
                    var next = curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, (double)i / SectionSamples));
                    _chords[index++] = new(before, next);
                    _largestStep = Math.Max(_largestStep, next.OffsetFrom(before).Length);
                    before = next;
                }
            }
        }

        internal (RailContact Contact, RailAnchor Anchor) Locate(BSplineCurve rail, double tolerance, CancellationToken token)
        {
            var candidates = new List<SearchSpan>();
            SearchSpan? closest = null;
            var subdivisions = rail.Degree == 1 ? 1 : RailSubdivisions;
            Span<(double FirstParameter, double SecondParameter, double Distance)> pairs = stackalloc (double, double, double)[2];
            for (var i = rail.Degree; i < rail.ControlPoints.Length; i++)
            {
                var lower = rail.Knots[i];
                var upper = rail.Knots[i + 1];
                if (upper <= lower)
                    continue;
                for (var j = 0; j < subdivisions; j++)
                {
                    token.ThrowIfCancellationRequested();
                    var a = double.Lerp(lower, upper, (double)j / subdivisions);
                    var b = double.Lerp(lower, upper, (double)(j + 1) / subdivisions);
                    if (a == b)
                        continue;
                    var first = rail.Evaluate(a);
                    var last = rail.Evaluate(b, SplineKnotSide.Left);
                    var pad = tolerance + _largestStep;
                    if (subdivisions > 1)
                    {
                        var center = rail.Evaluate(double.Lerp(a, b, .5));
                        pad += 2 * center.OffsetFrom(first.Midpoint(last)).Length;
                    }
                    var extent = new Bounds3d(first).Include(last);
                    if (!extent.TryIntersect(_bounds.Expand(pad), out _))
                        continue;
                    var chord = new LineSegment3d(first, last);
                    var distance = double.PositiveInfinity;
                    var parameter = 0d;
                    foreach (var sectionChord in _chords)
                    {
                        var count = chord.GetClosestPairs(sectionChord, pairs);
                        for (var k = 0; k < count; k++)
                            if (pairs[k].Distance < distance)
                                (distance, parameter) = (pairs[k].Distance, pairs[k].FirstParameter);
                    }
                    var span = new SearchSpan(a, b, double.Lerp(a, b, parameter), distance);
                    if (closest is not { } known || span.Distance < known.Distance)
                        closest = span;
                    if (distance <= pad)
                        candidates.Add(span);
                }
            }
            if (candidates.Count == 0)
                candidates.Add(closest ?? new(rail.DomainStart, rail.DomainEnd, double.Lerp(rail.DomainStart, rail.DomainEnd, .5),
                    double.PositiveInfinity));

            var best = (Contact: default(RailContact), Anchor: default(RailAnchor));
            var minimum = double.PositiveInfinity;
            foreach (var span in candidates)
            {
                token.ThrowIfCancellationRequested();
                Sample(span.Start);
                Sample(span.End);
                Sample(span.Seed);
                if (minimum == 0)
                    break;
                var lo = span.Start;
                var hi = span.End;
                for (var i = 0; i < 48; i++)
                {
                    token.ThrowIfCancellationRequested();
                    var width = hi - lo;
                    var a = hi - Golden * width;
                    var b = lo + Golden * width;
                    if (!(lo < a && a < b && b < hi))
                        break;
                    if (Sample(a) < Sample(b))
                        hi = b;
                    else
                        lo = a;
                }
                Sample(double.Lerp(lo, hi, .5));
            }
            if (!(minimum <= tolerance))
                throw new ArgumentException("A guide rail does not pass through every spatial section.");
            return best;

            double Sample(double parameter)
            {
                var point = rail.Evaluate(parameter);
                var (anchor, distance) = FindRailAnchor(_section, point);
                if (distance < minimum)
                    (best, minimum) = ((new(parameter, point), anchor), distance);
                return distance;
            }
        }

        private readonly record struct SearchSpan(double Start, double End, double Seed, double Distance);
    }
}
