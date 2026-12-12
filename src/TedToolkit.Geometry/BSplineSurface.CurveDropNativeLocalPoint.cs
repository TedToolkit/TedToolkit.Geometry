// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/surface_point_solve/p3.rs::{local_point_solve_1_body,find_next_step,find_boundary_solution}
// and p2.rs::{step,adjust_step,converged_on_boundary,pushing_boundary,snap_to_boundaries}.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private sealed partial class CurveDropTrace
    {
        private const double NativeLocalLoose = 100 * 1e-6;

        private readonly record struct NativeLocalEvaluation(SurfaceDerivatives3d Jet, Vector3d Gap)
        {
            public double F => Gap.Dot(Jet.DerivativeU) / Math.Max(.0001, Jet.DerivativeU.Length);
            public double G => Gap.Dot(Jet.DerivativeV) / Math.Max(.0001, Jet.DerivativeV.Length);
            public double Residual => Math.Abs(F) + Math.Abs(G);

            public bool Converged(double tolerance) => Gap.Length < tolerance || Residual < tolerance;
        }

        // Covers regular, ownerless minimize on a full singly closed spline chart when
        // the first unsuspicious Newton step reaches the closed boundary, or the guess
        // already pushes that boundary. Returns false outside that local-step sequence.
        // The general solver owns saddle exits, plane/line retries, and other boundary steps.
        private bool ReadNativeLocalSeamPoint(Point3d target, Point2d guess, bool closedU, out Point2d solution)
        {
            solution = default;
            if (bounds != surface.ActiveSurfaceBounds || IsClosed(alongU: !closedU) || !IsClosed(alongU: closedU))
                return false;

            var closedAxis = closedU ? SurfaceSeamDirections.U : SurfaceSeamDirections.V;
            var point = Clamp(guess);
            var at = ReadNativeLocalEvaluation(target, point);
            var tight = SurfaceEffectiveZero * (1 + target.MaximumMagnitude);
            if (at.Converged(SurfaceEffectiveZero / 1000) || !IsRegularNativeLocalPoint(at))
                return false;

            var pushing = ReadNativeLocalPushing(point, at, tight);
            if (pushing == SurfaceSeamDirections.None)
            {
                if (!TryNativeLocalFirstNewton(target, point, at, tight, out point, out at) ||
                    ReadNativeLocalPushing(point, at, tight) != closedAxis)
                    return false;

                // A regular Newton step reports StillIterating. Native moves across the
                // seam before inspecting that reason, so a successful move can walk again.
                if (ApplyNativeLocalBoundaryMove(target, ref point, ref at, tight, closedAxis))
                {
                    solution = point;
                    return true;
                }
            }
            else if (pushing != closedAxis)
            {
                return false;
            }

            // FindNextStep first tries the boundary iso here. An outward solution reports
            // OutOfBounds. The outer loop still applies its seam move before stopping.
            if (!TryNativeLocalBoundaryIso(target, ref point, ref at, tight, closedU))
                return false;

            ApplyNativeLocalBoundaryMove(target, ref point, ref at, tight, closedAxis);
            solution = point;
            return true;
        }

        private NativeLocalEvaluation ReadNativeLocalEvaluation(Point3d target, Point2d uv)
        {
            // LocalPointSolve_1 enables continuation while comparing the clamped and
            // proportional steps. The proportional step can round past the active range.
            var jet = surface.ActiveSurfaceBounds.Contains(uv)
                ? surface.EvaluateJet(uv.X, uv.Y, SplineKnotSide.Right, SplineKnotSide.Right)
                : CertifiedSplinePartials.ContinueBoundaryJet(new(surface), uv, 2, SplineKnotSide.Right, SplineKnotSide.Right);
            return new(jet, jet.Position.OffsetFrom(target));
        }

        private static bool IsRegularNativeLocalPoint(NativeLocalEvaluation at)
        {
            var u = at.Jet.DerivativeU.LengthSquared;
            var v = at.Jet.DerivativeV.LengthSquared;
            return u > SurfaceEffectiveZero * SurfaceEffectiveZero && v > SurfaceEffectiveZero * SurfaceEffectiveZero &&
                !(u < v / 1e8 && u < NativeScheduleParameterZero) &&
                !(v < u / 1e8 && v < NativeScheduleParameterZero);
        }

        private SurfaceSeamDirections ReadNativeLocalPushing(Point2d point, NativeLocalEvaluation at, double tolerance)
        {
            if (!TryNativeLinearCombination(at.Jet.DerivativeU, at.Jet.DerivativeV, at.Gap.Scale(-1), out var step))
                return SurfaceSeamDirections.None;

            var u = (point.X < bounds.U.Min + SurfaceEffectiveZero && step.X < -tolerance) ||
                (point.X > bounds.U.Max - SurfaceEffectiveZero && step.X > tolerance);
            var v = (point.Y < bounds.V.Min + SurfaceEffectiveZero && step.Y < -tolerance) ||
                (point.Y > bounds.V.Max - SurfaceEffectiveZero && step.Y > tolerance);
            return (u ? SurfaceSeamDirections.U : SurfaceSeamDirections.None) |
                (v ? SurfaceSeamDirections.V : SurfaceSeamDirections.None);
        }

        private bool TryNativeLocalFirstNewton(Point3d target, Point2d point, NativeLocalEvaluation at, double tight,
            out Point2d uv, out NativeLocalEvaluation next)
        {
            uv = default;
            next = default;
            var jet = at.Jet;
            var su = jet.DerivativeU;
            var sv = jet.DerivativeV;
            var un = su.Divide(su.Length);
            var vn = sv.Divide(sv.Length);
            var f = at.Gap.Dot(un);
            var g = at.Gap.Dot(vn);
            var fu1 = su.Dot(un);
            var gv1 = sv.Dot(vn);
            var fu2 = at.Gap.Dot(UnitDerivative(su, un, jet.DerivativeUU));
            var gv2 = at.Gap.Dot(UnitDerivative(sv, vn, jet.DerivativeVV));
            // In native FindNextStep a suspect Newton step enters plane/line search.
            if (fu2 < -.90 * fu1 || gv2 < -.90 * gv1)
                return false;

            var fu = fu1 + fu2;
            var gv = gv1 + gv2;
            var fv = sv.Dot(un) + at.Gap.Dot(UnitDerivative(su, un, jet.DerivativeUV));
            var gu = su.Dot(vn) + at.Gap.Dot(UnitDerivative(sv, vn, jet.DerivativeUV));
            var determinant = fu * gv - gu * fv;
            var numeratorU = -(f * gv - g * fv);
            var numeratorV = -(fu * g - gu * f);
            if (Math.Abs(determinant) <= SurfaceEffectiveZero * Math.Abs(numeratorU) ||
                Math.Abs(determinant) <= SurfaceEffectiveZero * Math.Abs(numeratorV))
                return false;

            var step = new Vector2d(numeratorU / determinant, numeratorV / determinant);
            // Native's large-step clipping never participates on this path.
            if (!double.IsFinite(step.X) || !double.IsFinite(step.Y) ||
                Math.Abs(step.X) > .4 * bounds.Width || Math.Abs(step.Y) > .4 * bounds.Height)
                return false;

            var proposed = new Point2d(point.X + step.X, point.Y + step.Y);
            uv = Clamp(proposed);
            next = ReadNativeLocalEvaluation(target, uv);
            var uScale = uv.X == proposed.X ? 1.0 : (uv.X - point.X) / (proposed.X - point.X);
            var vScale = uv.Y == proposed.Y ? 1.0 : (uv.Y - point.Y) / (proposed.Y - point.Y);
            var boundScale = Math.Min(uScale, vScale);
            if (SurfaceEffectiveZero <= boundScale && boundScale <= 1 - SurfaceEffectiveZero)
            {
                var proportional = new Point2d(point.X + boundScale * (proposed.X - point.X),
                    point.Y + boundScale * (proposed.Y - point.Y));
                var scaled = ReadNativeLocalEvaluation(target, proportional);
                if (scaled.Residual < next.Residual)
                {
                    uv = proportional;
                    next = scaled;
                }
            }

            // Exact-normal/singular stops and suspect Newton retries are separate native paths.
            if (!IsRegularNativeLocalPoint(next) || next.Converged(tight))
                return false;
            var change = new Vector2d(uv.X - point.X, uv.Y - point.Y);
            return !(uv != proposed && change.Length / step.Length < SurfaceEffectiveZero * SurfaceEffectiveZero) &&
                Math.Abs(change.X) <= .2 * bounds.Width && Math.Abs(change.Y) <= .2 * bounds.Height &&
                (next.Residual <= at.Residual * .75 || next.Residual <= NativeLocalLoose);

            static Vector3d UnitDerivative(Vector3d derivative, Vector3d unit, Vector3d higher) =>
                higher.Subtract(unit.Scale(unit.Dot(higher))).Divide(derivative.Length);
        }

        // Returns true when LocalPointSolve_1 stops here regardless of FindNextStep's reason.
        private bool ApplyNativeLocalBoundaryMove(Point3d target, ref Point2d point, ref NativeLocalEvaluation at,
            double tight, SurfaceSeamDirections axis)
        {
            if (ReadNativeLocalPushing(point, at, -SurfaceEffectiveZero) != axis)
                return false;

            var along = axis == SurfaceSeamDirections.U ? bounds.V : bounds.U;
            var station = axis == SurfaceSeamDirections.U ? point.Y : point.X;
            var residual = axis == SurfaceSeamDirections.U ? at.G : at.F;
            if (!(Math.Abs(residual) < tight ||
                (station < along.Min + tight && residual > -tight) ||
                (station > along.Max - tight && residual < tight)))
                return false;

            SnapNativeLocalPointToBounds(target, ref point, ref at);
            if (!(at.Gap.Length > NativeLocalLoose))
                return true;

            var (seam, opposite) = surface.FindSeam(point, Brep.DefaultTolerance);
            if (seam != axis || opposite.Length != 1)
                return true;

            point = opposite[0];
            at = ReadNativeLocalEvaluation(target, point);
            return false;
        }

        private bool TryNativeLocalBoundaryIso(Point3d target, ref Point2d point, ref NativeLocalEvaluation at,
            double tight, bool closedU, bool acceptEitherDirection = false)
        {
            var axis = closedU ? SurfaceSeamDirections.U : SurfaceSeamDirections.V;
            var pushing = ReadNativeLocalPushing(point, at, -tight);
            if (pushing != axis && (!acceptEitherDirection || pushing != SurfaceSeamDirections.Both || !closedU))
                return false;
            SnapNativeLocalPointToBounds(target, ref point, ref at);
            if (acceptEitherDirection && pushing == SurfaceSeamDirections.Both &&
                ReadNativeLocalPushing(point, at, tight) != SurfaceSeamDirections.None)
                return true;

            var cross = closedU ? bounds.U : bounds.V;
            var along = closedU ? bounds.V : bounds.U;
            var atLow = (closedU ? point.X : point.Y) < cross.Midpoint;
            var fixedParameter = atLow ? cross.Min : cross.Max;
            var iso = surface.ExtractIsocurve(fixedParameter, nameof(fixedParameter), null, fixedU: closedU,
                fixedSide: atLow ? SplineKnotSide.Right : SplineKnotSide.Left);
            var seed = closedU ? point.Y : point.X;
            var candidate = BSplineCurve.SolveLocalPointExtremum(iso, target, seed, new(), along);
            if (candidate is not { } foot)
                return false;

            var updated = closedU ? new Point2d(point.X, foot.Parameters.Min) : new(foot.Parameters.Min, point.Y);
            var refined = ReadNativeLocalEvaluation(target, updated);
            var oldResidual = closedU ? at.G : at.F;
            var newResidual = closedU ? refined.G : refined.F;
            if (Math.Abs(newResidual) < Math.Abs(oldResidual))
            {
                point = updated;
                at = refined;
            }
            var error = at.Gap.Dot(closedU ? refined.Jet.DerivativeU : refined.Jet.DerivativeV);
            return (atLow ? error > -tight : error < tight) && (acceptEitherDirection ||
                (!at.Converged(tight) && ReadNativeLocalPushing(point, at, tight) == axis));
        }

        private void SnapNativeLocalPointToBounds(Point3d target, ref Point2d point, ref NativeLocalEvaluation at)
        {
            double u = point.X, v = point.Y;
            if (u == bounds.U.Min || u == bounds.U.Max || v == bounds.V.Min || v == bounds.V.Max)
                return;
            u = NativeLocalSnap(u, bounds.U);
            v = NativeLocalSnap(v, bounds.V);
            var snapped = new Point2d(u, v);
            if (snapped == point)
                return;

            var evaluated = ReadNativeLocalEvaluation(target, snapped);
            if (evaluated.Gap.Length <= at.Gap.Length)
            {
                point = snapped;
                at = evaluated;
            }

            static double NativeLocalSnap(double parameter, ParameterInterval range) =>
                parameter <= range.Min + NativeLocalLoose ? range.Min :
                parameter >= range.Max - NativeLocalLoose ? range.Max : parameter;
        }
    }
}
