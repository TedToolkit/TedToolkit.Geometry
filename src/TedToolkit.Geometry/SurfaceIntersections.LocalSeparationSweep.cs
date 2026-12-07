// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts monotone local-field sweeps and true ray placement from ssi/src/trace2d.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SplinePairSection
    {
        private bool TryTraceLocalSweep(BezierSectionPatch a, BezierSectionPatch b, SplineLocalSeparationField field,
            BernsteinSurfacePolynomial active, Bounds2d predictorDomain, Vector3d direction, double roundoff,
            CancellationToken cancellationToken, bool useFieldEdges = false)
        {
            var u = SlopeMargin(active, SurfaceParameterAxis.U, field.GradientError * predictorDomain.Width);
            var v = SlopeMargin(active, SurfaceParameterAxis.V, field.GradientError * predictorDomain.Height);
            if (!(Math.Max(u, v) > 0))
                return false;
            // Fix the other coordinate and solve on lines whose actual separation is strictly monotone.
            var acrossU = u >= v;
            var slope = Math.Max(u, v);
            var zero = Math.Min(roundoff, slope * 1e-9);
            if (TryTraceSharedLocalEdge(a, b, field, active, predictorDomain, direction, acrossU, slope, roundoff, cancellationToken))
                return true;
            List<SectionUvPair>? sites = null;
            if (useFieldEdges)
            {
                var enclosure = ReadLocalTargetBounds(field, predictorDomain);
                if (TargetBoxesApart(enclosure))
                    return true;
                sites = [];
                if (!ReadLocalFieldEdges(a, b, field, active, predictorDomain, direction, roundoff, sites, cancellationToken))
                    return false;
                if (!FitsTarget(enclosure))
                    ReadSectionEdges(b.Surface, a.Surface, false, roundoff, sites, cancellationToken);
            }
            return TraceBoundaryIntervals(a, b, acrossU ? 1 : 0, Solve, roundoff, cancellationToken, sites);

            BoundSectionStatus Solve(double station, SectionUvPair guess, out SectionUvPair site)
            {
                cancellationToken.ThrowIfCancellationRequested();
                site = default;
                if (!(station >= -1e-9 && station <= 1 + 1e-9))
                    return BoundSectionStatus.Unresolved;
                station = Math.Clamp(station, 0, 1);
                var parameter = Math.Clamp(acrossU ? guess.First.X : guess.First.Y, 0, 1);
                if (Read(parameter, out var interpolated) && Math.Abs(interpolated.LineParameter) <= zero)
                    return Place(parameter, interpolated, out site);

                var lo = 0d;
                var hi = 1d;
                if (!Read(lo, out var left) || !Read(hi, out var right))
                    return BoundSectionStatus.Unresolved;
                if (Math.Abs(left.LineParameter) <= zero)
                    return Place(lo, left, out site);
                if (Math.Abs(right.LineParameter) <= zero)
                    return Place(hi, right, out site);
                if ((left.LineParameter > 0) == (right.LineParameter > 0))
                    return Math.Min(Math.Abs(left.LineParameter), Math.Abs(right.LineParameter)) > roundoff
                        ? BoundSectionStatus.Outside : BoundSectionStatus.Unresolved;

                for (var i = 0; i < 64; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var fraction = i % 4 == 3 ? .5 : -left.LineParameter / (right.LineParameter - left.LineParameter);
                    var at = double.Lerp(lo, hi, Math.Clamp(fraction, .1, .9));
                    if (!Read(at, out var hit))
                        return BoundSectionStatus.Unresolved;
                    if (Math.Abs(hit.LineParameter) <= zero || hi - lo <= 1e-10 && Math.Abs(hit.LineParameter) <= roundoff)
                        return Place(at, hit, out site);
                    if ((hit.LineParameter > 0) == (left.LineParameter > 0))
                        (lo, left) = (at, hit);
                    else
                        (hi, right) = (at, hit);
                }
                return BoundSectionStatus.Unresolved;

                bool Read(double across, out SplineCellLineHit hit)
                {
                    var uv = Coordinates(across);
                    var point = a.Surface.Evaluate(uv.X, uv.Y);
                    return TryReadLocalRay(b.Surface, field.Series, direction,
                        new(predictorDomain.U.Evaluate(uv.X), predictorDomain.V.Evaluate(uv.Y)), point, out hit);
                }

                BoundSectionStatus Place(double across, SplineCellLineHit hit, out SectionUvPair site)
                {
                    site = default;
                    if (!UnitSquare.Contains(hit.Parameters, 1e-8))
                        return BoundSectionStatus.Outside;
                    var st = UnitSquare.Clamp(hit.Parameters);
                    var uv = Coordinates(across);
                    if (a.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(b.Surface.Evaluate(st.X, st.Y)).Length > tolerance / 64)
                        return BoundSectionStatus.Unresolved;
                    site = new(uv, st);
                    return BoundSectionStatus.Inside;
                }

                Point2d Coordinates(double across) => acrossU ? new(across, station) : new(station, across);
            }

            static double SlopeMargin(BernsteinSurfacePolynomial p, SurfaceParameterAxis axis, double error)
            {
                var (lo, hi) = p.Differentiate(axis).CoefficientBounds;
                return Math.Max(lo, -hi) - error;
            }
        }

        private static bool TryReadLocalRay(BSplineSurface b, SplineSeparationSeries series, Vector3d direction,
            Point2d at, Point3d point, out SplineCellLineHit hit)
        {
            var s = Math.Clamp((at.X - LocalWindow.Min.X) / LocalWindow.Width, 0, 1);
            var t = Math.Clamp((at.Y - LocalWindow.Min.Y) / LocalWindow.Height, 0, 1);
            var seed = new Point2d(series.SecondU.Evaluate(s, t), series.SecondV.Evaluate(s, t));
            return TryIntersectContinuedCell(b, new(point, direction), seed, series.Distance.Evaluate(s, t), out hit);
        }
    }
}
