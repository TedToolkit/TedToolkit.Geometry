// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the regular forward subset of surface_drop_curve.rs::{next_point,step_size,span_deviation},
// surface_tracer.rs::{trace_curve_base,flush_curve}, and nurbs/iges.rs::correct_dir.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private sealed partial class CurveDropTrace
    {
        private const double ClippedTraceRootZero = 1e-6;
        private const double ClippedTraceAngle = 20.0 * Math.PI / 180.0;

        private readonly record struct NativeClippedTracePoint(double T, Point2d Uv, Vector2d Rate,
            Point3d Lift, Vector3d Normal, Vector3d Tangent, double Distance, double Deviation);

        private readonly record struct NativeClippedStep(bool Accepted, bool Clipped, double Angle, double Deviation,
            NativeClippedTracePoint Point, bool BoundaryHit = false);

        private bool TryFinishNativeClippedFallback(BSplineCurve spline, ParameterInterval interval, ParameterInterval piece,
            Bounds2d baseChart, List<NativeClippedTracePoint> curvePoints, out SurfaceCurveDrop drop)
        {
            drop = default;
            if (curvePoints.Count == 0 || IsClosed(alongU: true) || IsClosed(alongU: false))
                return false;
            var knots = new List<double>();
            foreach (var knot in spline.Knots)
                if (knots.Count == 0 || knot != knots[^1])
                    knots.Add(knot);
            var oldStep = 0.0;
            for (var count = 0; count <= 1000; count++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var last = curvePoints[^1];
                oldStep = StepSize(last.T, oldStep);
                if (oldStep < ClippedTraceRootZero)
                    return Flush(out drop);

                var next = NextPoint(ref last, oldStep);
                if (next.BoundaryHit)
                {
                    curvePoints[^1] = last;
                    return Flush(out drop);
                }
                var decreased = false;
                while (!next.Accepted)
                {
                    oldStep /= 2.0;
                    if (oldStep < ClippedTraceRootZero)
                    {
                        curvePoints[^1] = last;
                        return Flush(out drop);
                    }
                    decreased = true;
                    next = NextPoint(ref last, oldStep);
                }
                if (!next.Clipped && !decreased && next.Deviation < tolerance / 8.0 && next.Angle < ClippedTraceAngle / 2.0)
                {
                    while (next.Accepted && !next.Clipped)
                    {
                        var previous = next;
                        oldStep = StepSize(last.T, oldStep * 2.0);
                        next = NextPoint(ref last, oldStep);
                        if (!next.Accepted || next.Point.T <= previous.Point.T + SurfaceEffectiveZero)
                        {
                            oldStep /= 2.0;
                            next = previous;
                            break;
                        }
                    }
                }
                curvePoints[^1] = last;
                if (oldStep < ClippedTraceRootZero)
                    return Flush(out drop);
                curvePoints.Add(next.Point);
            }
            return Flush(out drop);

            double StepSize(double t, double previous)
            {
                if (Math.Abs(t - piece.Max) < ClippedTraceRootZero)
                    return 0.0;
                var lower = 0;
                var upper = knots.Count - 1;
                while (upper > lower + 1)
                {
                    var middle = (lower + upper) / 2;
                    if (t >= knots[middle])
                        lower = middle;
                    else
                        upper = middle;
                }
                var end = Math.Min(knots[upper], piece.Max);
                if (Math.Abs(end - t) < ClippedTraceRootZero)
                    return upper + 1 < knots.Count ? knots[upper + 1] - end : 0.0;
                return t + previous > end || previous <= SurfaceEffectiveZero ? end - t : previous;
            }

            NativeClippedStep NextPoint(ref NativeClippedTracePoint last, double step)
            {
                var inputStep = step;
                var clipped = Math.Abs(last.T + step - piece.Max) < SurfaceEffectiveZero * (1.0 + interval.Length);
                if (!clipped)
                {
                    step = baseChart.ClipLine(last.Uv, last.Rate, step);
                    var boundaryTolerance = Math.Max(ClippedTraceRootZero, step / 100);
                    if (step < inputStep && OnBaseBoundary(last.Uv, boundaryTolerance))
                    {
                        if (Math.Abs(last.Rate.X) * 100 < Math.Abs(last.Rate.Y))
                        {
                            last = last with { Rate = new(0, last.Rate.Y) };
                            step = baseChart.ClipLine(last.Uv, last.Rate, inputStep);
                        }
                        else if (Math.Abs(last.Rate.Y) * 100 < Math.Abs(last.Rate.X))
                        {
                            last = last with { Rate = new(last.Rate.X, 0) };
                            step = baseChart.ClipLine(last.Uv, last.Rate, inputStep);
                        }
                    }
                    if (Math.Abs(step) <= SurfaceEffectiveZero)
                        return new(false, false, 0, 0, default, BoundaryHit: true);
                    if (step < inputStep - SurfaceEffectiveZero * inputStep)
                    {
                        if (OnBaseBoundary(last.Uv, SurfaceEffectiveZero))
                            step = inputStep;
                        else
                            clipped = true;
                    }
                }

                var predicted = new Point2d(last.Uv.X + step * last.Rate.X, last.Uv.Y + step * last.Rate.Y);
                if (inputStep > step * 1.2)
                    inputStep = step;
                var nextT = last.T + inputStep;
                if (!TryGetFoot(nextT, baseChart.Clamp(predicted), out var foot) ||
                    !TryReadNativeClippedTracePoint(piece, nextT, foot, out var next))
                    return default;
                var uZero = Math.Abs(last.Rate.X) < ClippedTraceRootZero && Math.Abs(next.Rate.X) < ClippedTraceRootZero;
                var vZero = Math.Abs(last.Rate.Y) < ClippedTraceRootZero && Math.Abs(next.Rate.Y) < ClippedTraceRootZero;
                if (uZero || vZero)
                {
                    last = last with { Rate = new(uZero ? 0 : last.Rate.X, vZero ? 0 : last.Rate.Y) };
                    next = next with { Rate = new(uZero ? 0 : next.Rate.X, vZero ? 0 : next.Rate.Y) };
                }
                var delta = foot.OffsetFrom(last.Uv);
                if (delta.Length < SurfaceEffectiveZero)
                    return new(false, clipped, 0, 0, default, BoundaryHit: true);
                var angle = last.Tangent.AngleTo(next.Tangent);
                if (last.Rate.LengthSquared < 1e-24 || last.Rate.Dot(delta) < 0.0 ||
                    (angle > ClippedTraceAngle && step > 100 * SurfaceEffectiveZero))
                    return default;

                var deviationSquared = 0.0;
                var hermite = new CubicHermite2d(last.Uv, last.Rate, next.Uv, next.Rate, inputStep);
                for (var i = 1; i <= 5; i++)
                {
                    var fraction = i / 6.0;
                    var sample = baseChart.Clamp(hermite.Evaluate(fraction));
                    if (!TryGetFoot(last.T + fraction * inputStep, sample, out var actual))
                        return default;
                    var expected = surface.Evaluate(actual.X, actual.Y);
                    var evaluated = surface.Evaluate(sample.X, sample.Y);
                    deviationSquared = Math.Max(deviationSquared, expected.OffsetFrom(evaluated).LengthSquared);
                    if (deviationSquared > tolerance * tolerance)
                        return default;
                }
                return new(true, clipped, angle, Math.Sqrt(deviationSquared), next);
            }

            bool OnBaseBoundary(Point2d p, double zone) =>
                NearNativeDropBoundary(p.X, baseChart.U, zone) || NearNativeDropBoundary(p.Y, baseChart.V, zone);

            bool TryGetFoot(double t, Point2d seed, out Point2d uv)
            {
                var point = spline.Evaluate(t);
                uv = default;
                if (surface.TrySolvePointFromSeed(point, seed, SurfacePointQuery.Normal, SurfaceEffectiveZero, bounds, out var local))
                    uv = local.Parameters;
                else if (!TryReadNativeClippedTerminalNormal(point, seed, out uv))
                {
                    var nearest = double.PositiveInfinity;
                    foreach (var candidate in surface.SolvePoint(point, new(DistanceTolerance: SurfaceEffectiveZero), bounds))
                    {
                        var p = candidate.Parameters.Min;
                        var by = Math.Abs(p.X - seed.X) + Math.Abs(p.Y - seed.Y);
                        if (by < nearest)
                        {
                            nearest = by;
                            uv = p;
                        }
                    }
                    if (double.IsPositiveInfinity(nearest))
                        return false;
                }

                // TestPoint uses the bounded chart and the explicit right-hand jets, independently
                // of the clock-relative jets used by ComputePointValues and the UV tangent.
                var p0 = bounds.Clamp(uv);
                var jet = surface.EvaluateWithDerivatives(p0.X, p0.Y, SplineKnotSide.Right, SplineKnotSide.Right);
                if (!jet.DerivativeU.Cross(jet.DerivativeV).TryNormalizeDirection(out var n))
                    return false;
                var gap = point.OffsetFrom(jet.Point);
                return gap.Subtract(n.Scale(gap.Dot(n))).Length < tolerance;
            }

            bool Flush(out SurfaceCurveDrop result)
            {
                result = default;
                if (curvePoints.Count < 2 || curvePoints[^1].T <= curvePoints[0].T)
                    return false;
                var points = new List<Point3d> { AsPoint(curvePoints[0].Uv) };
                var expanded = new List<double>();
                var first = curvePoints[0];
                var maximumDistance = first.Distance;
                var maximumDeviation = first.Deviation;
                var previous = first;
                expanded.AddRange([first.T, first.T, first.T, first.T]);
                foreach (var next in curvePoints.Skip(1))
                {
                    var dt = next.T - previous.T;
                    if (dt < 0.0 || (dt == 0.0 && next.T != first.T))
                        return false;
                    var c1 = new Point2d(previous.Uv.X + dt * previous.Rate.X / 3.0, previous.Uv.Y + dt * previous.Rate.Y / 3.0);
                    var c2 = new Point2d(next.Uv.X - dt * next.Rate.X / 3.0, next.Uv.Y - dt * next.Rate.Y / 3.0);
                    var mid = new Point2d((previous.Uv.X + 3.0 * c1.X + 3.0 * c2.X + next.Uv.X) / 8.0,
                        (previous.Uv.Y + 3.0 * c1.Y + 3.0 * c2.Y + next.Uv.Y) / 8.0);
                    maximumDeviation = Math.Max(maximumDeviation, next.Deviation);
                    var jet = surface.EvaluateWithDerivatives(mid.X, mid.Y);
                    var midGap = spline.Evaluate((previous.T + next.T) / 2.0).OffsetFrom(jet.Point);
                    if (midGap.Length > maximumDistance && jet.DerivativeU.Cross(jet.DerivativeV).TryNormalizeDirection(out var n))
                        maximumDistance = Math.Max(maximumDistance, Math.Abs(midGap.Dot(n)));
                    maximumDistance = Math.Max(maximumDistance,
                        Math.Abs(spline.Evaluate(next.T).OffsetFrom(next.Lift).Dot(next.Normal)));
                    if (dt != 0.0)
                    {
                        // IGES end-knot correction drops controls 1..3 for each zero-length initial
                        // segment, retaining the first control and the outgoing handles of the last start.
                        expanded.AddRange([next.T, next.T, next.T]);
                        points.AddRange([AsPoint(c1), AsPoint(c2), AsPoint(next.Uv)]);
                    }
                    previous = next;
                }
                expanded.Add(previous.T);
                result = new(new CurveOnSurface(surface, BSplineCurve.FromControlNet(3, points.ToArray(), expanded.ToArray()),
                    baseChart), maximumDistance, maximumDeviation);
                return true;
            }

            static Point3d AsPoint(Point2d uv) => new(uv.X, uv.Y, 0.0);
        }

        private bool TryReadNativeClippedTracePoint(ParameterInterval piece, double t, Point2d uv,
            out NativeClippedTracePoint point)
        {
            point = default;
            var sp = curve.EvaluateJet(t, t <= piece.Midpoint ? SplineKnotSide.Right : SplineKnotSide.Left);
            var jet = surface.EvaluateWithDerivatives(uv.X, uv.Y,
                uv.X <= bounds.U.Midpoint ? SplineKnotSide.Right : SplineKnotSide.Left,
                uv.Y <= bounds.V.Midpoint ? SplineKnotSide.Right : SplineKnotSide.Left);
            if (!jet.DerivativeU.Cross(jet.DerivativeV).TryNormalizeDirection(out var normal))
                return false;
            var tangent = sp.FirstDerivative.Subtract(normal.Scale(sp.FirstDerivative.Dot(normal)));
            if (tangent.LengthSquared < 1e-24 || !TryNativeLinearCombination(jet.DerivativeU, jet.DerivativeV, tangent, out var rate))
                return false;
            var gap = sp.Position.OffsetFrom(jet.Point);
            var distance = gap.Dot(normal);
            point = new(t, uv, rate, jet.Point, normal, tangent, distance, gap.Subtract(normal.Scale(distance)).Length);
            return true;
        }

        private bool TryReadNativeClippedTerminalNormal(Point3d target, Point2d seed, out Point2d uv)
        {
            uv = default;
            var guess = bounds.Clamp(seed);
            var at = ReadNativeLocalEvaluation(target, guess);
            if (bounds.U.Max >= surface.ActiveSurfaceBounds.U.Max || guess.Y <= bounds.V.Min || guess.Y >= bounds.V.Max ||
                !IsRegularNativeLocalPoint(at) ||
                !TryNativeLinearCombination(at.Jet.DerivativeU, at.Jet.DerivativeV, at.Gap.Scale(-1), out var step) ||
                guess.X + step.X < bounds.U.Max)
                return false;

            // The regular high-U interior chart bound has no cross-seam mate. Its station is
            // decided by the local closest isocurve and the signed Normal boundary residual.
            var section = surface.ExtractIsocurve(bounds.U.Max, nameof(bounds), null, fixedU: true, fixedSide: SplineKnotSide.Left);
            if (BSplineCurve.SolveLocalPointExtremum(section, target, guess.Y, new(), bounds.V) is not { } found)
                return false;
            var site = new Point2d(bounds.U.Max, found.Parameters.Min);
            var refined = ReadNativeLocalEvaluation(target, site);
            if (!IsRegularNativeLocalPoint(refined) || site.Y <= bounds.V.Min || site.Y >= bounds.V.Max)
                return false;
            var tight = SurfaceEffectiveZero * (1.0 + target.MaximumMagnitude);
            var su = refined.Jet.DerivativeU;
            var error = refined.Gap.Dot(su);
            if (su.Dot(su) + refined.Gap.Dot(refined.Jet.DerivativeUU) < 0.0)
                error = -error;
            if (error >= tight || Math.Abs(refined.G) >= tight || !refined.Converged(NativeLocalLoose))
                return false;
            uv = site;
            return true;
        }

        private readonly record struct CubicHermite2d(Point2d Start, Vector2d StartRate, Point2d End, Vector2d EndRate, double Step)
        {
            public Point2d Evaluate(double fraction)
            {
                var square = fraction * fraction;
                var cube = square * fraction;
                var b0 = 2 * cube - 3 * square + 1;
                var b1 = cube - 2 * square + fraction;
                var b2 = -2 * cube + 3 * square;
                var b3 = cube - square;
                return new(b0 * Start.X + b1 * (StartRate.X * Step) + b2 * End.X + b3 * (EndRate.X * Step),
                    b0 * Start.Y + b1 * (StartRate.Y * Step) + b2 * End.Y + b3 * (EndRate.Y * Step));
            }
        }
    }
}
