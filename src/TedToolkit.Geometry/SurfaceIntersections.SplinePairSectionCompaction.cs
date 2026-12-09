// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SplinePairSection
    {
        private bool TryCompactRegularSection(
            (BSplineCurve Curve, BSplineCurve First, BSplineCurve Second, double FirstBound, double SecondBound) source,
            out (BSplineCurve Curve, BSplineCurve First, BSplineCurve Second, double FirstBound, double SecondBound) result)
        {
            result = source;
            var curve = CompactSectionCurve(source.Curve);
            var trimA = CompactSectionCurve(source.First, first, firstDomain);
            var trimB = CompactSectionCurve(source.Second, second, secondDomain);
            if (curve is null || trimA is null || trimB is null)
                return false;
            if (ReferenceEquals(curve, source.Curve) && ReferenceEquals(trimA, source.First) &&
                ReferenceEquals(trimB, source.Second))
                return true;

            var limit = tolerance / 8;
            if (!TryBoundCompactedLift(source.Curve, source.First, curve, trimA, first, firstDomain, source.FirstBound, limit,
                    out var boundA) ||
                !TryBoundCompactedLift(source.Curve, source.Second, curve, trimB, second, secondDomain, source.SecondBound, limit,
                    out var boundB))
                return false;
            result = (curve, trimA, trimB, boundA, boundB);
            return true;
        }

        private static BSplineCurve? CompactSectionCurve(BSplineCurve source, BSplineSurface? support = null, Bounds2d domain = default)
        {
            // Use the same model distance as Full's coincident-control check.
            const double coincidentControlDistance = 1e-6;
            const int maximumEdits = 2;
            var curve = source;
            for (var edits = 0; edits <= maximumEdits; edits++)
            {
                if (ReadMetric(curve) is not { } metric)
                    return null;
                if (metric.FindCoincidentControlSpan(coincidentControlDistance) is not { } shortSpan)
                    return curve;
                if (edits == maximumEdits)
                    return null;

                // Reduce a C0 knot by a single copy. Keep the knot itself, its clock,
                // and the original active cell decomposition for the lift proof.
                var edited = TryRemoveAt(shortSpan.Min) ?? TryRemoveAt(shortSpan.Max);
                if (edited is null)
                    return null;
                curve = edited;

                BSplineCurve? TryRemoveAt(double knot)
                {
                    if (curve.Degree < 2 || !(curve.DomainStart < knot && knot < curve.DomainEnd) ||
                        SplineBasis.ReadKnotMultiplicity(curve.Knots, knot) != curve.Degree)
                        return null;
                    var (candidate, removed) = curve.RemoveKnot(knot, double.MaxValue);
                    if (removed != 1 || candidate.DomainStart != source.DomainStart || candidate.DomainEnd != source.DomainEnd ||
                        candidate.ControlPoints[0] != source.ControlPoints[0] || candidate.ControlPoints[^1] != source.ControlPoints[^1] ||
                        ReadMetric(candidate) is not { } candidateMetric)
                        return null;
                    var next = candidateMetric.FindCoincidentControlSpan(coincidentControlDistance);
                    return next is { } remaining && remaining.Min <= shortSpan.Min ? null : candidate;
                }
            }
            return null;

            BSplineCurve? ReadMetric(BSplineCurve spline) =>
                support is null ? spline : ReadSectionTrimMetric(spline, support, domain);
        }

        private static BSplineCurve? ReadSectionTrimMetric(BSplineCurve curve, BSplineSurface support, Bounds2d domain)
        {
            // Match Full validation's tangent metric at the middle of a spline trim.
            var point = curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, .5));
            var uv = new Point2d(point.X, point.Y);
            if (!domain.Contains(uv))
                return null;
            var (_, u, v) = support.EvaluateWithDerivatives(uv.X, uv.Y, SplineKnotSide.Left, SplineKnotSide.Left);
            if (!u.TryNormalizeDirection(out var along) || !v.Cross(along).TryNormalizeDirection(out _))
                return null;
            var map = new Transform3d(default, u, v);
            var controls = Array.ConvertAll(curve.ControlPoints.ToArray(), p => map.Transform(p));
            return BSplineCurve.FromControlNet(curve.Degree, controls, curve.Knots, curve.Weights);
        }

        private static bool TryBoundCompactedLift(BSplineCurve oldCurve, BSplineCurve oldTrim, BSplineCurve curve, BSplineCurve trim,
            BSplineSurface support, Bounds2d domain, double oldBound, double limit, out double bound)
        {
            bound = oldBound;
            var hold = new ParameterInterval(oldCurve.DomainStart, oldCurve.DomainEnd);
            foreach (var cell in SplitAtKnots(oldCurve.Knots, hold))
            {
                var sameCurve = HasSameActiveSectionBasis(oldCurve, curve, cell.Min);
                var sameTrim = HasSameActiveSectionBasis(oldTrim, trim, cell.Min);
                if (sameCurve && sameTrim)
                    continue;
                var spatialMoved = 0d;
                var trimMoved = 0d;
                if ((!sameCurve && !oldCurve.TryBoundCorrespondenceGap(cell, curve, cell, out spatialMoved)) ||
                    (!sameTrim && !oldTrim.TryBoundCorrespondenceGap(cell, trim, cell, out trimMoved)))
                    return false;
                var movement = ((RoundedInterval)spatialMoved)
                    .TightAdd(BoundSectionTrimMovement(oldTrim, trim, support, domain, cell, trimMoved));
                if (!(movement.High <= limit))
                    return false;
                var composed = ((RoundedInterval)oldBound).TightAdd(movement).High;
                if (!(composed <= limit) && !CurveGapQueries.TryBoundLiftGapInDomain(curve, trim, support, domain, cell,
                        limit, default, out composed))
                    return false;
                bound = Math.Max(bound, composed);
            }
            return bound <= limit;
        }

        private static double BoundSectionTrimMovement(BSplineCurve oldTrim, BSplineCurve trim, BSplineSurface support,
            Bounds2d domain, ParameterInterval cell, double movement)
        {
            if (movement == 0)
                return 0;
            if (!CurveGapQueries.TryEncloseCurve(oldTrim, cell, out var a) || !CurveGapQueries.TryEncloseCurve(trim, cell, out var b))
                return double.PositiveInfinity;
            var u = a.X.Hull(b.X);
            var v = a.Y.Hull(b.Y);
            if (!domain.U.Contains(u.Low) || !domain.U.Contains(u.High) || !domain.V.Contains(v.Low) || !domain.V.Contains(v.High) ||
                !SurfaceCertification.TryEncloseChartJet(support, u, v, SurfaceCertification.ChartJet.PartialU, out var du) ||
                !SurfaceCertification.TryEncloseChartJet(support, u, v, SurfaceCertification.ChartJet.PartialV, out var dv))
                return double.PositiveInfinity;
            return du.ScaledLength().TightAdd(dv.ScaledLength()).TightMultiply(movement).High;
        }

        private static bool HasSameActiveSectionBasis(BSplineCurve oldCurve, BSplineCurve curve, double start)
        {
            if (ReferenceEquals(oldCurve, curve))
                return true;
            var degree = oldCurve.Degree;
            var a = SplineBasis.FindSpan(oldCurve.Knots, degree, start, SplineKnotSide.Right) - degree;
            var b = SplineBasis.FindSpan(curve.Knots, degree, start, SplineKnotSide.Right) - degree;
            return oldCurve.Knots.Slice(a, 2 * degree + 2).SequenceEqual(curve.Knots.Slice(b, 2 * degree + 2)) &&
                oldCurve.ControlPoints.Slice(a, degree + 1).SequenceEqual(curve.ControlPoints.Slice(b, degree + 1)) &&
                (oldCurve.Weights.IsEmpty && curve.Weights.IsEmpty ||
                    !oldCurve.Weights.IsEmpty && !curve.Weights.IsEmpty &&
                    oldCurve.Weights.Slice(a, degree + 1).SequenceEqual(curve.Weights.Slice(b, degree + 1)));
        }
    }
}
