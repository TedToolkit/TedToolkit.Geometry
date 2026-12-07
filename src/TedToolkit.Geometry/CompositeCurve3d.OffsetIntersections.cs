// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts intersection break collection in SmCompositeCurve::IntersectAndTrimOffsets, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class CompositeCurve3d
{
    /// <summary>Splits raw offset pieces at their mutual intersections and self-intersections.</summary>
    /// <param name="offsets">The raw pieces in processing order. Each curve and its domain must remain stable during use.</param>
    /// <param name="tolerance">A finite positive model-space tolerance. Intersection search uses one thousandth of this value.</param>
    /// <returns>Retained pieces in input and parameter order, with their original geometry, parameterization, and provenance.</returns>
    /// <remarks>
    /// When a shared trace reaches an end of both operands, the earlier operand loses the overlapping end.
    /// For a self-overlap the earlier traversal loses its overlapping end. The other range boundaries become cut sites.
    /// For positive parameter widths below 1e-6 or five-chord lengths below tolerance divided by 100, the span is discarded.
    /// Non-spline operands use a matched-parameter spline fit for intersection discovery. The cuts apply to the raw geometry.
    /// </remarks>
    /// <exception cref="ArgumentException">A piece or its curve has an invalid domain.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is nonfinite or nonpositive.</exception>
    /// <exception cref="ArithmeticException">A required curve fit, intersection, or trimmed piece cannot be represented.</exception>
    public static CompositeOffsetPiece[] SplitOffsetsAtIntersections(ReadOnlySpan<CompositeOffsetPiece> offsets, double tolerance = 1e-5)
        => SplitOffsets(offsets, tolerance, [], 0);

    private static CompositeOffsetPiece[] SplitOffsets(ReadOnlySpan<CompositeOffsetPiece> offsets, double tolerance,
        ReadOnlySpan<Point3d> endpointTargets, double distance)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        var intersectionTolerance = tolerance / 1000;
        var minimumLength = tolerance / 100;
        var domains = new ParameterInterval[offsets.Length];
        var splines = new BSplineCurve[offsets.Length];
        var breaks = new SortedSet<double>[offsets.Length];
        for (var i = 0; i < offsets.Length; i++)
        {
            var curve = offsets[i]?.Curve;
            if (curve is null || !(curve.DomainStart < curve.DomainEnd && double.IsFinite(curve.DomainEnd - curve.DomainStart)))
                throw new ArgumentException("Each raw offset requires a curve with a finite domain of positive width.", nameof(offsets));

            domains[i] = ParameterInterval.FromEndpoints(curve.DomainStart, curve.DomainEnd);
            breaks[i] = [];
            splines[i] = OffsetIntersectionSpline(curve, intersectionTolerance);
        }

        var result = new List<CompositeOffsetPiece>();
        for (var i = 0; i < offsets.Length; i++)
        {
            var first = splines[i];
            for (var j = i; j < offsets.Length && domains[i].Length > 0; j++)
            {
                var secondDomain = domains[j];
                if (secondDomain.Length == 0)
                    continue;
                var second = splines[j];
                var contacts = i == j
                    ? first.IntersectSelf(intersectionTolerance, domains[i])
                    : first.IntersectCurve(ReferenceEquals(first, second) ? CopyIntersectionSpline(second) : second,
                        intersectionTolerance, domains[i], secondDomain);

                foreach (var point in contacts.Points)
                {
                    breaks[i].Add(domains[i].Clamp(point.FirstParameter));
                    breaks[j].Add(secondDomain.Clamp(point.SecondParameter));
                }

                foreach (var overlap in contacts.LinearOverlaps.Concat(contacts.CurvedOverlaps)
                             .OrderBy(range => range.FirstParameters.Min))
                {
                    var current = domains[i];
                    var from = current.Clamp(overlap.FirstParameters.Min);
                    var to = current.Clamp(overlap.FirstParameters.Max);
                    if (from == to)
                        continue;
                    var otherFrom = secondDomain.Clamp(overlap.SecondStartParameter);
                    var otherTo = secondDomain.Clamp(overlap.SecondEndParameter);
                    var atStart = current.Classify(from) is IntervalPointLocation.Start or IntervalPointLocation.Both;
                    var atEnd = current.Classify(to) is IntervalPointLocation.End or IntervalPointLocation.Both;
                    var touchesOtherEnd = secondDomain.Classify(otherFrom) != IntervalPointLocation.Inside ||
                                          secondDomain.Classify(otherTo) != IntervalPointLocation.Inside;
                    if ((atStart || atEnd) && touchesOtherEnd)
                    {
                        domains[i] = atStart ? new(to, current.Max) : new(current.Min, from);
                        continue;
                    }

                    breaks[i].Add(from);
                    breaks[i].Add(to);
                    breaks[j].Add(otherFrom);
                    breaks[j].Add(otherTo);
                }
            }

            var retained = domains[i];
            if (retained.Length > 0 && !endpointTargets.IsEmpty)
                AddOffsetEndpointBreaks(offsets[i].Curve, first, retained, endpointTargets, distance, intersectionTolerance, breaks[i]);
            var start = retained.Min;
            foreach (var end in breaks[i])
            {
                if (end <= retained.Min || end >= retained.Max || EqualOffsetBreak(start, end) || EqualOffsetBreak(end, retained.Max))
                    continue;
                AppendPiece(offsets[i], start, end, minimumLength, result);
                start = end;
            }
            AppendPiece(offsets[i], start, retained.Max, minimumLength, result);
        }
        return result.ToArray();
    }

    private static BSplineCurve OffsetIntersectionSpline(ICurve3d curve, double tolerance)
    {
        if (ConvertExact(curve) is { } spline)
            return spline;
        var fitTolerance = Math.Max(double.Epsilon, tolerance / 8);
        var fit = curve.ApproximateAsSpline(fitTolerance,
            options: new(MatchParameterization: true, RecognizeCircularArcs: false, SplineRetention: SplineApproximationRetention.AlwaysFit));
        if (fit.MaximumSampledDeviation > fitTolerance || fit.Curve is not BSplineCurve approximation)
            throw new ArithmeticException("The raw offset could not be fitted for intersection at the requested tolerance.");
        return approximation;
    }

    private static BSplineCurve CopyIntersectionSpline(BSplineCurve curve) =>
        BSplineCurve.FromControlNet(curve.Degree, curve.ControlPoints, curve.Knots, curve.Weights);

    private static bool EqualOffsetBreak(double first, double second) =>
        Math.Abs(first - second) <= 1e-12 * (1 + Math.Max(Math.Abs(first), Math.Abs(second)));

    private static void AppendPiece(CompositeOffsetPiece input, double start, double end, double minimumLength,
        List<CompositeOffsetPiece> results)
    {
        if (end - start < 1e-6)
            return;
        var curve = input.Curve;
        var provenance = input.Provenance;
        var domain = new ParameterInterval(start, end);
        var full = domain.HasSameBounds(curve.DomainStart, curve.DomainEnd);
        if (CurveLength.MeasureChords(domain, 5, curve.Evaluate, SplineKnotSide.Left) < minimumLength)
            return;
        if (full)
        {
            results.Add(input);
            return;
        }

        ICurve3d slice = curve switch
        {
            BSplineCurve spline => spline.Extract(domain),
            OffsetCurve3d offset => offset.Trim(domain),
            HomogeneousBSplineCurve homogeneous => homogeneous.Extract(domain),
            _ => new OffsetPieceSlice(curve, domain),
        };
        if (provenance.Kind == CurveOffsetPieceKind.Segment)
        {
            var source = provenance.Source;
            var interval = slice is OffsetCurve3d offset
                ? offset.SourceInterval
                : new ParameterInterval(ToOriginal(start), ToOriginal(end));
            provenance = provenance with { Source = source with { Interval = interval } };

            double ToOriginal(double parameter)
            {
                var width = curve.DomainEnd - curve.DomainStart;
                var fraction = source.Reversed ? (curve.DomainEnd - parameter) / width : (parameter - curve.DomainStart) / width;
                return source.Interval.Evaluate(fraction);
            }
        }
        results.Add(new(slice, provenance));
    }

    private sealed class OffsetPieceSlice(ICurve3d curve, ParameterInterval interval) : ICurve3d
    {
        public double DomainStart => interval.Min;
        public double DomainEnd => interval.Max;

        public Point3d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right) =>
            curve.Evaluate(parameter, EvaluationSide(parameter, side));

        public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side) =>
            curve.EvaluateJet(parameter, EvaluationSide(parameter, side));

        private SplineKnotSide EvaluationSide(double parameter, SplineKnotSide side)
        {
            if (!(interval.Min <= parameter && parameter <= interval.Max))
                throw new ArgumentOutOfRangeException(nameof(parameter));
            return parameter == interval.Min ? SplineKnotSide.Right : parameter == interval.Max ? SplineKnotSide.Left : side;
        }
    }
}
