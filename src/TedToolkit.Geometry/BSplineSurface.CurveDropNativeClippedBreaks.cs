// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the curve-is-on-surface break collection in intersect/surface_drop_curve.rs::boundary_start_points.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private sealed partial class CurveDropTrace
    {
        private List<double> ReadNativeClippedBreaks(BSplineCurve source, ParameterInterval interval)
        {
            const double endpointZero = 1e-8;
            const double grazingAngle = 1e-4 * Math.PI / 180;
            var breaks = new List<double> { interval.Min, interval.Max };
            Collect(surface.CreateIsoCurveAtU(bounds.U.Min), bounds.V);
            Collect(surface.CreateIsoCurveAtV(bounds.V.Min), bounds.U);
            Collect(surface.CreateIsoCurveAtU(bounds.U.Max), bounds.V);
            Collect(surface.CreateIsoCurveAtV(bounds.V.Max), bounds.U);
            foreach (var line in _dropKnotLines)
            {
                if (line.AlongU)
                    Collect(surface.CreateIsoCurveAtU(line.Coordinate), bounds.V);
                else
                    Collect(surface.CreateIsoCurveAtV(line.Coordinate), bounds.U);
            }
            for (var i = source.Degree + 1; i < source.Knots.Length - source.Degree - 1;)
            {
                var knot = source.Knots[i];
                var next = i + 1;
                while (next < source.Knots.Length && source.Knots[next] == knot)
                    next++;
                if (next - i >= source.Degree && interval.Contains(knot) &&
                    CurveContinuity.Evaluate(source, knot).Parametric == CurveContinuityOrder.Position)
                    Add(knot);
                i = next;
            }
            for (var i = 0; i < breaks.Count; i++)
            {
                foreach (var knot in source.Knots)
                    if (Math.Abs(breaks[i] - knot) < endpointZero)
                    {
                        breaks[i] = knot;
                        break;
                    }
            }
            return breaks;

            void Collect(BSplineCurve side, ParameterInterval domain)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var result = source.IntersectCurve(side, tolerance, interval, domain);
                foreach (var hit in result.Points)
                    ConsiderStart(side, hit.FirstParameter, hit.SecondParameter);
                CollectRanges(side, result.LinearOverlaps);
                CollectRanges(side, result.CurvedOverlaps);
            }

            void CollectRanges(BSplineCurve side, SplineCurveOverlap[] overlaps)
            {
                foreach (var overlap in overlaps)
                {
                    var start = overlap.FirstParameters.Min;
                    var end = overlap.FirstParameters.Max;
                    var gap = source.Evaluate(start).OffsetFrom(side.Evaluate(overlap.SecondStartParameter)).Length;
                    if (gap > tolerance / 100)
                        continue;
                    if (Math.Abs(end - interval.Min) > endpointZero && Math.Abs(end - interval.Max) > endpointZero)
                        Add(end);
                    ConsiderStart(side, start, overlap.SecondStartParameter);
                }
            }

            void ConsiderStart(BSplineCurve side, double t, double at)
            {
                if (Math.Abs(t - interval.Min) < endpointZero || Math.Abs(t - interval.Max) < endpointZero)
                    return;
                var first = source.EvaluateWithDerivative(t).Derivative;
                var second = side.EvaluateWithDerivative(at).Derivative;
                var angle = first.AngleTo(second);
                if (first.LengthSquared <= SurfaceEffectiveZero * SurfaceEffectiveZero ||
                    second.LengthSquared <= SurfaceEffectiveZero * SurfaceEffectiveZero ||
                    Math.Min(angle, Math.PI - angle) > grazingAngle)
                    Add(t);
            }

            void Add(double t)
            {
                var zero = SurfaceEffectiveZero * 100 * (1 + Math.Abs(t));
                var i = 0;
                while (i < breaks.Count)
                {
                    if (Math.Abs(t - breaks[i]) < zero)
                        return;
                    if (t < breaks[i])
                        break;
                    i++;
                }
                breaks.Insert(i, t);
            }
        }
    }
}
