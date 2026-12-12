// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/surface_point_solve/p3.rs::find_next_step and p2.rs::{line_search,line_search_bracketted}.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private sealed partial class CurveDropTrace
    {
        private enum NativeRestrictedStepOutcome { Continue, Converged, Outside, Unable }

        private readonly record struct NativeLocalBoundaryHits(int U, int V);

        private readonly record struct NativeLocalTrial(Point2d Uv, NativeLocalEvaluation At, NativeLocalBoundaryHits Hits,
            bool Suspect);

        /// <summary>Advances one native Minimize step after its initial boundary-iso branch.</summary>
        /// <remarks>The chart contains a regular spline without a pole or a bilinear control net.</remarks>
        private bool TryReadNativeRestrictedRegularStep(Point3d target, Point2d previous, NativeLocalEvaluation before,
            double tight, ref NativeLocalBoundaryHits hits, out Point2d uv, out NativeLocalEvaluation next,
            out NativeRestrictedStepOutcome outcome)
        {
            uv = previous;
            next = before;
            outcome = NativeRestrictedStepOutcome.Continue;
            if (!IsRegularNativeLocalPoint(before))
                return false;
            var haveNewton = TryBuildTrial(target, previous, before, hits, usePlane: false, out var newton);
            if (haveNewton && !IsRegularNativeLocalPoint(newton.At))
                return false;
            if (haveNewton)
            {
                var delta = newton.Uv.OffsetFrom(previous);
                if (newton.At.Converged(tight) ||
                    (!newton.Suspect && Math.Abs(delta.X) <= .2 * bounds.Width &&
                     Math.Abs(delta.Y) <= .2 * bounds.Height &&
                     (newton.At.Residual <= before.Residual * .75 || newton.At.Residual <= NativeLocalLoose)))
                {
                    (uv, next, hits) = (newton.Uv, newton.At, newton.Hits);
                    return true;
                }
            }

            var havePlane = TryBuildTrial(target, previous, before, hits, usePlane: true, out var plane);
            if (havePlane && !IsRegularNativeLocalPoint(plane.At))
                return false;
            if (havePlane && plane.At.Converged(tight))
            {
                (uv, next, hits) = (plane.Uv, plane.At, plane.Hits);
                return true;
            }
            if (!haveNewton && !havePlane)
            {
                outcome = newton.Hits.U != 0 || newton.Hits.V != 0
                    ? NativeRestrictedStepOutcome.Outside : NativeRestrictedStepOutcome.Unable;
                return true;
            }

            var norm0 = before.Gap.Length;
            if (havePlane && TryTrialBoundary(target, tight, ref plane) &&
                plane.At.Gap.Length <= norm0 && (!haveNewton || plane.At.Gap.Length <= newton.At.Gap.Length))
            {
                (uv, next, hits) = (plane.Uv, plane.At, plane.Hits);
                outcome = SelectBoundaryOutcome(uv, next, tight);
                return true;
            }
            if (haveNewton && TryTrialBoundary(target, tight, ref newton) &&
                newton.At.Gap.Length < norm0 + SurfaceEffectiveZero &&
                (!havePlane || newton.At.Gap.Length < plane.At.Gap.Length + SurfaceEffectiveZero))
            {
                (uv, next, hits) = (newton.Uv, newton.At, newton.Hits);
                outcome = SelectBoundaryOutcome(uv, next, tight);
                return true;
            }

            if (haveNewton)
            {
                var line = Search(target, previous, before, newton.Uv, newton.At);
                newton = newton with { Uv = line.Uv, At = line.At };
            }
            if (havePlane)
            {
                var line = Search(target, previous, before, plane.Uv, plane.At);
                plane = plane with { Uv = line.Uv, At = line.At };
            }
            var selected = haveNewton && (!havePlane || newton.At.Gap.Length < plane.At.Gap.Length) ? newton : plane;
            (uv, next, hits) = (selected.Uv, selected.At, selected.Hits);
            if (Math.Abs(hits.U) > 3 || Math.Abs(hits.V) > 3)
                outcome = NativeRestrictedStepOutcome.Outside;
            else if (next.Gap.Length >= norm0 || uv.OffsetFrom(previous).Length < SurfaceEffectiveZero * SurfaceEffectiveZero)
                outcome = Math.Abs(hits.U) > 1 || Math.Abs(hits.V) > 1
                    ? NativeRestrictedStepOutcome.Outside : NativeRestrictedStepOutcome.Unable;
            return true;
        }

        private NativeRestrictedStepOutcome SelectBoundaryOutcome(Point2d uv, NativeLocalEvaluation at, double tight) =>
            ReadNativeLocalPushing(uv, at, tight) == SurfaceSeamDirections.None
                ? NativeRestrictedStepOutcome.Converged : NativeRestrictedStepOutcome.Outside;

        private bool TryTrialBoundary(Point3d target, double tight, ref NativeLocalTrial trial)
        {
            var point = trial.Uv;
            var at = trial.At;
            var accepted = TryNativeRestrictedIsoExit(target, ref point, ref at, tight);
            trial = trial with { Uv = point, At = at };
            return accepted;
        }

        private bool TryBuildTrial(Point3d target, Point2d previous, NativeLocalEvaluation before,
            NativeLocalBoundaryHits hits, bool usePlane, out NativeLocalTrial trial)
        {
            trial = new(previous, before, hits, false);
            var jet = before.Jet;
            var su = jet.DerivativeU;
            var sv = jet.DerivativeV;
            var nu = su.Divide(su.Length);
            var nv = sv.Divide(sv.Length);
            var f = before.Gap.Dot(nu);
            var g = before.Gap.Dot(nv);
            var fu = su.Dot(nu);
            var gv = sv.Dot(nv);
            var fv = sv.Dot(nu);
            var gu = su.Dot(nv);
            var suspect = false;
            if (!usePlane)
            {
                var curvatureU = before.Gap.Dot(UnitDerivative(su, nu, jet.DerivativeUU));
                var curvatureV = before.Gap.Dot(UnitDerivative(sv, nv, jet.DerivativeVV));
                suspect = curvatureU < -fu * .9 || curvatureV < -gv * .9;
                fu += Math.Max(curvatureU, -fu * .9);
                gv += Math.Max(curvatureV, -gv * .9);
                fv += before.Gap.Dot(UnitDerivative(su, nu, jet.DerivativeUV));
                gu += before.Gap.Dot(UnitDerivative(sv, nv, jet.DerivativeUV));
            }
            var determinant = fu * gv - gu * fv;
            var numerU = -(f * gv - g * fv);
            var numerV = -(fu * g - gu * f);
            if (Math.Abs(determinant) <= SurfaceEffectiveZero * Math.Abs(numerU) ||
                Math.Abs(determinant) <= SurfaceEffectiveZero * Math.Abs(numerV))
                return false;

            var raw = new Point2d(previous.X + numerU / determinant, previous.Y + numerV / determinant);
            var delta = raw.OffsetFrom(previous);
            var originalLength = delta.Length;
            if (originalLength < SurfaceEffectiveZero * SurfaceEffectiveZero)
            {
                if (!bounds.Contains(raw))
                    return false;
                trial = new(raw, ReadNativeLocalEvaluation(target, raw), hits, suspect);
                return true;
            }

            var u = delta.X;
            var v = delta.Y;
            var maxU = .4 * bounds.Width;
            var maxV = .4 * bounds.Height;
            var sizeScale = 1d;
            if (Math.Abs(u) > maxU)
            {
                sizeScale = maxU / Math.Abs(u);
                u *= sizeScale;
            }
            if (Math.Abs(v) > maxV)
            {
                var scale = Math.Min(maxV / Math.Abs(v), sizeScale);
                v *= scale;
                sizeScale = Math.Min(scale, sizeScale);
            }
            var proposed = new Point2d(previous.X + u, previous.Y + v);
            var point = Clamp(proposed);
            var uHit = proposed.X < bounds.U.Min ? -1 : proposed.X > bounds.U.Max ? 1 : 0;
            var vHit = proposed.Y < bounds.V.Min ? -1 : proposed.Y > bounds.V.Max ? 1 : 0;
            var at = ReadNativeLocalEvaluation(target, point);
            if (uHit != 0 || vHit != 0)
            {
                var uScale = BoundaryScale(previous.X, proposed.X, bounds.U, uHit);
                var vScale = BoundaryScale(previous.Y, proposed.Y, bounds.V, vHit);
                var scale = Math.Min(uScale, vScale);
                if (SurfaceEffectiveZero <= scale && scale <= 1 - SurfaceEffectiveZero)
                {
                    var proportional = new Point2d(previous.X + scale * (proposed.X - previous.X),
                        previous.Y + scale * (proposed.Y - previous.Y));
                    var scaled = ReadNativeLocalEvaluation(target, proportional);
                    if (scaled.Residual < at.Residual)
                        (point, at) = (proportional, scaled);
                }
            }

            if ((uHit != 0 || vHit != 0 || sizeScale < 1) &&
                point.OffsetFrom(previous).Length / originalLength < SurfaceEffectiveZero * SurfaceEffectiveZero)
                suspect = true;
            hits = new(TrackBoundaryHit(hits.U, uHit, raw.X, bounds.U), TrackBoundaryHit(hits.V, vHit, raw.Y, bounds.V));
            trial = new(point, at, hits, suspect);
            return true;

            static Vector3d UnitDerivative(Vector3d derivative, Vector3d unit, Vector3d higher) =>
                higher.Subtract(unit.Scale(unit.Dot(higher))).Divide(derivative.Length);

            static double BoundaryScale(double start, double proposed, ParameterInterval range, int hit)
            {
                if (hit < 0)
                    return start >= range.Min ? (range.Min - start) / (proposed - start) : 0;
                if (hit > 0)
                    return start <= range.Max ? (range.Max - start) / (proposed - start) : 0;
                return 1;
            }

            static int TrackBoundaryHit(int previous, int hit, double station, ParameterInterval range)
            {
                if (hit == 0)
                    return range.Min + SurfaceEffectiveZero <= station && station <= range.Max - SurfaceEffectiveZero
                        ? 0 : previous;
                return previous * hit > 0 ? previous + hit : hit;
            }
        }

        private (Point2d Uv, NativeLocalEvaluation At) Search(Point3d target, Point2d from, NativeLocalEvaluation before,
            Point2d to, NativeLocalEvaluation after)
        {
            if (before.F * after.F < 0 && Math.Abs(before.F) > 10 * Math.Abs(before.G) &&
                Math.Abs(after.F) > 10 * Math.Abs(after.G))
                return SearchBracketed(target, from, before, to, after, alongU: true);
            if (before.G * after.G < 0 && Math.Abs(before.G) > 10 * Math.Abs(before.F) &&
                Math.Abs(after.G) > 10 * Math.Abs(after.F))
                return SearchBracketed(target, from, before, to, after, alongU: false);

            var beforeGap = before.Gap.Length;
            var afterGap = after.Gap.Length;
            var fraction = afterGap < beforeGap ? 1d : 0d;
            var best = Math.Min(beforeGap, afterGap);
            var initialBest = best;
            ReadOnlySpan<double> fractions = [.1, .2, .4, .7];
            foreach (var trial in fractions)
            {
                var point = InterpolateNativeRecovery(from, to, trial);
                var at = ReadNativeLocalEvaluation(target, point);
                var gap = at.Gap.Length;
                if (gap >= best)
                    continue;
                if (gap < initialBest * .50)
                    return (point, at);
                best = gap;
                fraction = trial;
            }
            if (fraction < .01 && beforeGap < afterGap)
            {
                var trial = Clamp(InterpolateNativeRecovery(from, to, -1));
                var gap = ReadNativeLocalEvaluation(target, trial).Gap.Length;
                if (gap < best)
                {
                    fraction = -1;
                    best = gap;
                }
            }
            if (fraction > .99 && afterGap < beforeGap)
            {
                var trial = Clamp(InterpolateNativeRecovery(from, to, 2));
                if (ReadNativeLocalEvaluation(target, trial).Gap.Length < best)
                    fraction = 2;
            }
            var chosen = Clamp(InterpolateNativeRecovery(from, to, fraction));
            return (chosen, ReadNativeLocalEvaluation(target, chosen));
        }

        private (Point2d Uv, NativeLocalEvaluation At) SearchBracketed(Point3d target, Point2d from,
            NativeLocalEvaluation before, Point2d to, NativeLocalEvaluation after, bool alongU)
        {
            var y0 = alongU ? before.F : before.G;
            var y1 = alongU ? after.F : after.G;
            var bestInput = Math.Min(Math.Abs(y0), Math.Abs(y1));
            var x0 = 0d;
            var x1 = 1d;
            var maximum = 5;
            var point = from;
            var at = before;
            for (var i = 0; i < maximum; i++)
            {
                var x = x0 - y0 * (x1 - x0) / (y1 - y0);
                point = Clamp(InterpolateNativeRecovery(from, to, x));
                at = ReadNativeLocalEvaluation(target, point);
                var y = alongU ? at.F : at.G;
                if (Math.Abs(y) < 1e-6)
                    break;
                if (i >= maximum - 1 && Math.Abs(y) >= bestInput)
                {
                    maximum += 5;
                    if (maximum > 30)
                        break;
                    x = (x0 + x1) / 2;
                    point = InterpolateNativeRecovery(from, to, x);
                    at = ReadNativeLocalEvaluation(target, point);
                    y = alongU ? at.F : at.G;
                }
                if (y * y0 < 0)
                    (x1, y1) = (x, y);
                else
                    (x0, y0) = (x, y);
            }
            return (point, at);
        }

        private static Point2d InterpolateNativeRecovery(Point2d from, Point2d to, double fraction) =>
            new((1.0 - fraction) * from.X + fraction * to.X, (1.0 - fraction) * from.Y + fraction * to.Y);
    }
}
