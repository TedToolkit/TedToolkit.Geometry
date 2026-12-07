// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the Bernstein edge roots and true placement in ssi/src/trace2d.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SplinePairSection
    {
        private static Bounds2d ReadLocalTargetBounds(SplineLocalSeparationField field, Bounds2d box)
        {
            var s = new ParameterInterval(
                (box.Min.X - LocalWindow.Min.X) / LocalWindow.Width, (box.Max.X - LocalWindow.Min.X) / LocalWindow.Width);
            var t = new ParameterInterval(
                (box.Min.Y - LocalWindow.Min.Y) / LocalWindow.Height, (box.Max.Y - LocalWindow.Min.Y) / LocalWindow.Height);
            var (u0, u1) = field.Series.SecondU.Restrict(s, t).CoefficientBounds;
            var (v0, v1) = field.Series.SecondV.Restrict(s, t).CoefficientBounds;
            var error = field.TargetParameterError;
            return new(u0 - error, v0 - error, u1 + error, v1 + error);
        }

        private static bool FitsTarget(Bounds2d enclosure) =>
            UnitSquare.Contains(enclosure.Min, 1e-9) && UnitSquare.Contains(enclosure.Max, 1e-9);

        private static bool TargetBoxesApart(Bounds2d enclosure) =>
            enclosure.Max.X < 0 || enclosure.Min.X > 1 || enclosure.Max.Y < 0 || enclosure.Min.Y > 1;

        private bool TryTraceSharedLocalEdge(BezierSectionPatch a, BezierSectionPatch b, SplineLocalSeparationField field,
            BernsteinSurfacePolynomial p, Bounds2d predictor, Vector3d direction, bool acrossU, double slope,
            double roundoff, CancellationToken cancellationToken)
        {
            var axis = acrossU ? SurfaceParameterAxis.U : SurfaceParameterAxis.V;
            for (var edge = 0; edge < 2; edge++)
            {
                var row = p.GetIsoparametricCoefficients(axis, edge);
                var max = row.Max(static value => Math.Abs(value));
                if (max > roundoff || (max + field.DistanceError) / slope * ReadDerivative(a, acrossU).Size > tolerance / 16)
                    continue;
                var at = (acrossU ? predictor.U : predictor.V).Evaluate(edge);
                var bound = ReadLocalTargetBounds(field, acrossU ? predictor.WithU(new(at, at)) : predictor.WithV(new(at, at)));
                if (!FitsTarget(bound))
                    continue;
                if (!Read(0, out var start) || !Read(1, out var end))
                    continue;
                if (TraceBoundaryIntervals(a, b, acrossU ? 1 : 0, Solve, roundoff, cancellationToken, [start, end]))
                    return true;

                BoundSectionStatus Solve(double station, SectionUvPair _, out SectionUvPair site) =>
                    Read(station, out site) ? BoundSectionStatus.Inside : BoundSectionStatus.Unresolved;

                bool Read(double station, out SectionUvPair site)
                {
                    site = default;
                    var uv = acrossU ? new Point2d(edge, station) : new(station, edge);
                    var local = new Point2d(predictor.U.Evaluate(uv.X), predictor.V.Evaluate(uv.Y));
                    var point = a.Surface.Evaluate(uv.X, uv.Y);
                    if (!TryReadLocalRay(b.Surface, field.Series, direction, local, point, out var hit) ||
                        Math.Abs(hit.LineParameter) > roundoff || !UnitSquare.Contains(hit.Parameters, 1e-8))
                        return false;
                    var st = UnitSquare.Clamp(hit.Parameters);
                    if (point.OffsetFrom(b.Surface.Evaluate(st.X, st.Y)).Length > tolerance / 64)
                        return false;
                    site = new(uv, st);
                    return true;
                }
            }
            return false;
        }

        private bool ReadLocalFieldEdges(BezierSectionPatch a, BezierSectionPatch b, SplineLocalSeparationField field,
            BernsteinSurfacePolynomial p, Bounds2d predictor, Vector3d direction, double roundoff, List<SectionUvPair> sites,
            CancellationToken cancellationToken)
        {
            var clear = Math.Max(field.DistanceError, roundoff);
            for (var side = 0; side < 4; side++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var variesU = side >= 2;
                var fixedValue = side % 2;
                var axis = variesU ? SurfaceParameterAxis.V : SurfaceParameterAxis.U;
                var coefficients = p.GetIsoparametricCoefficients(axis, fixedValue);
                if (coefficients.Min() > clear || coefficients.Max() < -clear)
                    continue;
                if (!Bezier.TryFindBernsteinRoots(coefficients, clear, out var roots))
                {
                    if (coefficients.Any(value => Math.Abs(value) > clear))
                        return false;
                    if (!TryPlace(.5, variesU, fixedValue, out _))
                        return false;
                    roots = [0, 1];
                }
                foreach (var root in roots)
                {
                    if (!TryPlace(root, variesU, fixedValue, out var site))
                        return false;
                    if (site is { } accepted && !sites.Any(existing => SameLocalSite(existing, accepted)))
                        sites.Add(accepted);
                }
            }
            return true;

            bool TryPlace(double t, bool variesU, double fixedValue, out SectionUvPair? site)
            {
                site = null;
                for (var attempt = 0; attempt <= 8; attempt++)
                {
                    var uv = variesU ? new Point2d(t, fixedValue) : new(fixedValue, t);
                    var place = new Point2d(predictor.U.Evaluate(uv.X), predictor.V.Evaluate(uv.Y));
                    if (!TryReadLocalRay(b.Surface, field.Series, direction, place, a.Surface.Evaluate(uv.X, uv.Y), out var hit))
                        return false;
                    if (Math.Abs(hit.LineParameter) <= roundoff)
                    {
                        if (UnitSquare.Contains(hit.Parameters, 1e-8))
                            site = new(uv, UnitSquare.Clamp(hit.Parameters));
                        return true;
                    }
                    if (!TryReadDirectionalStationary(a.Surface, b.Surface, direction, uv, hit.Parameters, hit.LineParameter, out var jet))
                        return false;
                    var slope = variesU ? jet.Gradient.X : jet.Gradient.Y;
                    if (slope == 0)
                        return false;
                    var next = t - hit.LineParameter / slope;
                    if (!(next >= 0 && next <= 1) || next == t)
                        return false;
                    t = next;
                }
                return false;
            }
        }
    }
}
