// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Ports the regular Newton branch of SolidCore's LocalPointSolve_1, FindNextStep and AdjustStep.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Reads a temporary ownerless STEP Minimize result when regular Newton reaches its iteration limit.</summary>
    /// <remarks>
    /// The starting parameter is on a closed U side. The generic seeded solve still handles
    /// local convergence and all routes that require a boundary solve or search.
    /// </remarks>
    private bool TryReadNativeStepMinimumAtIterationLimit(Point3d target, Bounds2d chart, Point2d seed,
        double callerZone, out Point2d parameter)
    {
        const double zero = 1e-12;
        const double loose = 1e-6 * 100;
        const int iterationLimit = 35;
        parameter = default;
        if (seed.X != chart.U.Min && seed.X != chart.U.Max)
            return false;

        var tight = zero * (1 + target.MaximumMagnitude);
        var maxStep = ControlPointCountU == 2 && ControlPointCountV == 2 ? 2.00 : 0.40;
        var current = seed;
        var at = EvaluateAt(current);
        if (!at.IsRegular || at.Converged(zero / 1000.0))
            return false;

        for (var i = 0; i < iterationLimit; i++)
        {
            // A first iterate probes a true outward step. Later iterates also probe a right-on boundary.
            if (PushingBoundary(current, at, i == 0 ? tight : -tight) || !TryNewton(at, out var step))
                return false;
            var proposed = new Point2d(current.X + step.X, current.Y + step.Y);
            var stepU = proposed.X - current.X;
            var stepV = proposed.Y - current.Y;
            var originalStepSize = Math.Sqrt(stepU * stepU + stepV * stepV);
            var sizeScale = 1.0;
            var maxU = maxStep * chart.Width;
            var maxV = maxStep * chart.Height;
            if (Math.Abs(stepU) > maxU)
            {
                sizeScale = maxU / Math.Abs(stepU);
                stepU *= sizeScale;
            }
            if (Math.Abs(stepV) > maxV)
            {
                var scale = Math.Min(maxV / Math.Abs(stepV), sizeScale);
                stepV *= scale;
                sizeScale = Math.Min(sizeScale, scale);
            }
            proposed = new(current.X + stepU, current.Y + stepV);
            var next = chart.Clamp(proposed);
            if (originalStepSize < zero * zero && next != proposed)
                return false;
            var moved = EvaluateAt(next);
            if (!moved.IsRegular)
                return false;

            if (next != proposed)
            {
                var scale = 1.0;
                if (next.X != proposed.X)
                    scale = (next.X - current.X) / (proposed.X - current.X);
                if (next.Y != proposed.Y)
                    scale = Math.Min(scale, (next.Y - current.Y) / (proposed.Y - current.Y));
                if (!(scale > 1.0 - zero || scale < zero))
                {
                    var proportional = new Point2d(current.X + scale * (proposed.X - current.X),
                        current.Y + scale * (proposed.Y - current.Y));
                    if (chart.Clamp(proportional) != proportional)
                        return false;
                    var candidate = EvaluateAt(proportional);
                    if (!candidate.IsRegular)
                        return false;
                    if (Residual(candidate) < Residual(moved))
                        (next, moved) = (proportional, candidate);
                }
            }

            // The measured branch takes only accepted Newton moves. Leave decisions that need
            // tangent-plane, line-search, singular, or seam-crossing state to other routes.
            var delta = next.OffsetFrom(current);
            if (moved.Converged(tight) || PushingBoundary(next, moved, -zero) ||
                ((sizeScale < 1.0 || next != proposed) && delta.Length / originalStepSize < zero * zero) ||
                Math.Abs(delta.X) > maxStep / 2.0 * chart.Width ||
                Math.Abs(delta.Y) > maxStep / 2.0 * chart.Height ||
                (Residual(moved) > Residual(at) * 0.75 && Residual(moved) > loose))
                return false;

            current = next;
            at = moved;
        }

        // LocalPointSolve_1 holds its last Minimize iterate at the cap. Global Solve still rejects
        // a qualifying axial local maximum before CheckSeams compares the two chart representatives.
        var u = at.Jet.DerivativeU;
        var v = at.Jet.DerivativeV;
        var uSquared = NativeClippedDot(u, u);
        var vSquared = NativeClippedDot(v, v);
        const double noise = zero * 1000;
        if (at.GapLength > callerZone && Math.Abs(NativeClippedDot(at.Gap, u)) <= callerZone &&
            Math.Abs(NativeClippedDot(at.Gap, v)) <= callerZone &&
            ((current.X > chart.U.Min + zero && current.X < chart.U.Max - zero && uSquared > noise &&
                uSquared + NativeClippedDot(at.Gap, at.Jet.DerivativeUU) < -noise) ||
             (current.Y > chart.V.Min + zero && current.Y < chart.V.Max - zero && vSquared > noise &&
                vSquared + NativeClippedDot(at.Gap, at.Jet.DerivativeVV) < -noise)))
            return false;

        parameter = current;
        return true;

        ClippedPointJet EvaluateAt(Point2d point) => ReadRegularClippedPoint(target, point, SplineKnotSide.Right);

        bool PushingBoundary(Point2d point, ClippedPointJet jet, double tolerance) =>
            TryClippedUvStep(jet, out var uvStep) &&
            ((point.X < chart.U.Min + zero && uvStep.X < -tolerance) ||
             (point.X > chart.U.Max - zero && uvStep.X > tolerance) ||
             (point.Y < chart.V.Min + zero && uvStep.Y < -tolerance) ||
             (point.Y > chart.V.Max - zero && uvStep.Y > tolerance));

        static double Residual(ClippedPointJet value) => value.SeamScore(SurfacePointQuery.Normal);

        static bool TryNewton(ClippedPointJet jet, out Vector2d step)
        {
            const double curvatureLimit = 0.90;
            step = default;
            var du = jet.Jet.DerivativeU;
            var dv = jet.Jet.DerivativeV;
            var lengthU = NativeClippedLength(du);
            var lengthV = NativeClippedLength(dv);
            if (lengthU < zero || lengthV < zero)
                return false;

            var unitU = du.Divide(lengthU);
            var unitV = dv.Divide(lengthV);
            var f = NativeClippedDot(jet.Gap, unitU);
            var g = NativeClippedDot(jet.Gap, unitV);
            var fu1 = NativeClippedDot(du, unitU);
            var fu2 = Second(unitU, lengthU, jet.Jet.DerivativeUU);
            var gv1 = NativeClippedDot(dv, unitV);
            var gv2 = Second(unitV, lengthV, jet.Jet.DerivativeVV);
            if (fu2 < -fu1 * curvatureLimit || gv2 < -gv1 * curvatureLimit)
                return false;

            var fu = fu1 + fu2;
            var gv = gv1 + gv2;
            var fv = NativeClippedDot(dv, unitU) + Second(unitU, lengthU, jet.Jet.DerivativeUV);
            var gu = NativeClippedDot(du, unitV) + Second(unitV, lengthV, jet.Jet.DerivativeUV);
            var determinant = fu * gv - gu * fv;
            var numeratorU = -(f * gv - g * fv);
            var numeratorV = -(fu * g - gu * f);
            if (Math.Abs(determinant) <= zero * Math.Abs(numeratorU) ||
                Math.Abs(determinant) <= zero * Math.Abs(numeratorV))
                return false;
            step = new(numeratorU / determinant, numeratorV / determinant);
            return true;

            double Second(Vector3d unit, double length, Vector3d derivative)
            {
                var change = derivative.Subtract(unit.Scale(NativeClippedDot(unit, derivative))).Divide(length);
                return NativeClippedDot(jet.Gap, change);
            }
        }
    }
}
