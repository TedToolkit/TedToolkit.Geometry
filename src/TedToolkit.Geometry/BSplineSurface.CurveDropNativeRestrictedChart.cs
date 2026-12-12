// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/surface_point_solve/p3.rs::local_point_solve_1_body
// for the regular, ownerless, singly U-closed G1 chart used by a clipped drop.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private sealed partial class CurveDropTrace
    {
        // One trace owns this flag and its exact natural-closure state. The legacy STEP
        // longest-run trace and full-chart local helper continue to have their own scope.
        private bool _useNativeRestrictedChart;

        private sealed class NativeRestrictedPointUnsupportedException()
            : ArithmeticException("The restricted ordinary drop reached an unsupported local point branch.")
        {
        }

        private sealed class NativeRestrictedSpanDepthException()
            : ArithmeticException("The restricted ordinary drop exceeded its pending span depth.")
        {
        }

        /// <summary>Reads the regular ordinary p3 continuation on a single G1 chart.</summary>
        /// <remarks>
        /// An empty completed result lets the clipped caller apply its ordinary-empty branch.
        /// Only the source scheduler's explicit stack depth refusal is a supported error outcome.
        /// </remarks>
        private ClippedOrdinaryStatus ReadNativeRestrictedOrdinary(BSplineCurve spline, ParameterInterval piece,
            out (SurfaceCurveDrop[] Curves, double Distance, double Deviation) result)
        {
            result = default;
            var natural = surface.ActiveSurfaceBounds;
            if (bounds == natural || bounds.V != natural.V ||
                (bounds.U.Min == natural.U.Min) == (bounds.U.Max == natural.U.Max) ||
                _dropKnotLines.Length != 0 ||
                (surface.ControlPointCountU == 2 && surface.ControlPointCountV == 2) ||
                !surface.IsClosed(SurfaceParameterAxis.U, natural, tolerance) ||
                surface.IsClosed(SurfaceParameterAxis.V, natural, tolerance))
                return ClippedOrdinaryStatus.Unsupported;

            _useNativeRestrictedChart = true;
            var parent = new CurveDropTrace(surface, spline, tolerance, natural, trim: false, cancellationToken);
            var uvTolerance = parent.ReadRegularStepUvTolerance();
            try
            {
                // The ordinary path queries Minimize/All at the requested interval start.
                // The earlier clipped Intersect UV chooses the G1 chart and nearest result.
                cancellationToken.ThrowIfCancellationRequested();
                var source = spline.EvaluateJet(piece.Min, SplineKnotSide.Right);
                if (!surface.TryReadNativeStepMinimizeFeet(source.Position, bounds,
                        Math.Max(tolerance / 100, SurfaceEffectiveZero), providerHasRationalNet: false, out var feet) ||
                    feet.Length != 1)
                    return ClippedOrdinaryStatus.Unsupported;

                var first = ReadNativeSeamPoint(piece.Min, feet[0], source, reverseTangent: false);
                if (first.GoodDrop == false)
                {
                    result = ([], 0, 0);
                    return ClippedOrdinaryStatus.Completed;
                }
                if (first.GoodDrop != true)
                    return ClippedOrdinaryStatus.Unsupported;

                // The p3 start classifier uses the natural periodic domain. The supported
                // seam-parallel sector rewrites the original to UMin, then appends UMax.
                // The schedule checks inclusion against the working chart in this order.
                var starts = parent.ReadRegularStepSeeds(feet[0], source.FirstDerivative, uvTolerance.X);
                if (starts.Length != 2 || starts[0].X != natural.U.Min || starts[1].X != natural.U.Max)
                    return ClippedOrdinaryStatus.Unsupported;

                var drop = DropRegularStepTrace(spline, piece, starts, uvTolerance, followKnotLines: false);
                result = (drop.Curves, drop.MaximumDistance, drop.MaximumDeviation);
                return ClippedOrdinaryStatus.Completed;
            }
            catch (NativeRestrictedSpanDepthException)
            {
                return ClippedOrdinaryStatus.Refused;
            }
            catch (NativeRestrictedPointUnsupportedException)
            {
                return ClippedOrdinaryStatus.Unsupported;
            }
        }

        private bool TryReadNativeRestrictedLocalPoint(Point3d target, Point2d guess, out Point2d solution)
        {
            solution = default;
            var natural = surface.ActiveSurfaceBounds;
            if (bounds == natural || bounds.V != natural.V ||
                (bounds.U.Min == natural.U.Min) == (bounds.U.Max == natural.U.Max))
                return false;

            var point = Clamp(guess);
            var at = ReadNativeLocalEvaluation(target, point);
            var tight = SurfaceEffectiveZero * (1 + target.MaximumMagnitude);
            if (!IsRegularNativeLocalPoint(at))
                return false;
            if (at.Converged(SurfaceEffectiveZero / 1000))
                return TryAcceptMinimum(point, at, out solution);

            var hits = default(NativeLocalBoundaryHits);
            for (var iteration = 0; iteration < 35; iteration++)
            {
                cancellationToken.ThrowIfCancellationRequested();

                // FindNextStep. A corner can stop before a boundary solve. The outer
                // loop still tests convergence and can move the terminal UV across a seam.
                var pushing = ReadNativeLocalPushing(point, at, tight);
                var outcome = NativeRestrictedStepOutcome.Outside;
                if (pushing != SurfaceSeamDirections.Both)
                {
                    var previous = point;
                    var previousAt = at;
                    var inspectBoundary = iteration > 0 || pushing != SurfaceSeamDirections.None;
                    if (inspectBoundary && TryNativeRestrictedIsoExit(target, ref point, ref at, tight))
                        outcome = SelectBoundaryOutcome(point, at, tight);
                    else if (!TryReadNativeRestrictedRegularStep(target, previous, previousAt, tight,
                                 ref hits, out point, out at, out outcome))
                        return false;
                }

                if (at.Converged(tight))
                    return TryAcceptMinimum(point, at, out solution);

                // ConvergedOnBoundary sees the working chart. IsOnSeam sees the
                // natural chart. SetUV stores the opposite without domain clamping.
                var boundary = ReadNativeLocalPushing(point, at, -SurfaceEffectiveZero);
                if (ConvergedOnNativeRestrictedBoundary(point, at, boundary, tight))
                {
                    SnapNativeLocalPointToBounds(target, ref point, ref at);
                    if (at.Gap.Length <= NativeLocalLoose)
                    {
                        solution = point;
                        return true;
                    }

                    var (along, other) = surface.FindSeam(point, SurfaceNeighborhoodTolerance);
                    var next = (boundary & SurfaceSeamDirections.U) != 0 &&
                        along == SurfaceSeamDirections.U && other.Length == 1 ? other[0] : point;
                    var difference = Math.Abs(next.X - point.X) + Math.Abs(next.Y - point.Y);
                    if (difference < SurfaceEffectiveZero * (1 + Math.Max(Math.Abs(next.X), Math.Abs(next.Y))))
                    {
                        solution = point;
                        return true;
                    }
                    point = next;
                    at = ReadNativeLocalEvaluation(target, point);
                }

                if (outcome != NativeRestrictedStepOutcome.Continue)
                {
                    if (outcome == NativeRestrictedStepOutcome.Converged)
                        return TryAcceptMinimum(point, at, out solution);
                    solution = point;
                    return true;
                }
            }

            // Minimize reports a found point after the local iteration limit.
            solution = point;
            return true;

            bool TryAcceptMinimum(Point2d uv, NativeLocalEvaluation evaluation, out Point2d minimum)
            {
                minimum = uv;
                if (evaluation.Gap.Length <= tight)
                    return true;
                var jet = evaluation.Jet;
                var a = jet.DerivativeU.LengthSquared + evaluation.Gap.Dot(jet.DerivativeUU);
                var b = jet.DerivativeU.Dot(jet.DerivativeV) + evaluation.Gap.Dot(jet.DerivativeUV);
                var c = jet.DerivativeV.LengthSquared + evaluation.Gap.Dot(jet.DerivativeVV);
                // A negative eigenvalue takes the separate leave_saddle path.
                var smallerEigenvalue = .5 * (a + c) - double.Hypot(.5 * (a - c), b);
                return smallerEigenvalue >= 0;
            }
        }

        private bool TryNativeRestrictedIsoExit(Point3d target, ref Point2d uv, ref NativeLocalEvaluation evaluation,
            double tight)
        {
            var boundary = ReadNativeLocalPushing(uv, evaluation, -tight);
            return boundary != SurfaceSeamDirections.None &&
                TryNativeLocalBoundaryIso(target, ref uv, ref evaluation, tight,
                    closedU: (boundary & SurfaceSeamDirections.U) != 0, acceptEitherDirection: true);
        }

        private bool ConvergedOnNativeRestrictedBoundary(Point2d point, NativeLocalEvaluation at,
            SurfaceSeamDirections boundary, double tight) =>
            ((boundary & SurfaceSeamDirections.U) != 0 && IsPerpendicular(at.G, point.Y, bounds.V, tight)) ||
            ((boundary & SurfaceSeamDirections.V) != 0 && IsPerpendicular(at.F, point.X, bounds.U, tight));

        private static bool IsPerpendicular(double error, double along, ParameterInterval interval, double tight) =>
            Math.Abs(error) < tight ||
            (along < interval.Min + tight && error > -tight) ||
            (along > interval.Max - tight && error < tight);
    }
}
