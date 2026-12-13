// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the regular starts of intersect/surface_drop_lib/p3.rs::drop_curve_base_in for authored STEP boundaries.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal bool TryDropRegularSeamPair(BSplineCurve curve, ParameterInterval range, Point2d start, double zone,
        out SurfaceCurveDrop lower, out SurfaceCurveDrop upper)
    {
        var tracer = new CurveDropTrace(this, curve, zone, ActiveSurfaceBounds, trim: false);
        return tracer.TryDropRegularSeamPair(curve, range, start, out lower, out upper);
    }

    internal bool TryDropRegularStepBoundary(BSplineCurve curve, ParameterInterval range, double zone,
        bool providerHasRationalNet, out SurfaceCurveDrop drop)
    {
        var tracer = new CurveDropTrace(this, curve, zone, ActiveSurfaceBounds, trim: false);
        return tracer.TryDropRegularStepBoundary(curve, range, providerHasRationalNet, out drop);
    }

    private sealed partial class CurveDropTrace
    {
        internal bool TryDropRegularSeamPair(BSplineCurve spline, ParameterInterval interval, Point2d start,
            out SurfaceCurveDrop lower, out SurfaceCurveDrop upper)
        {
            lower = upper = default;
            if (_dropKnotLines.Length != 0 || start.X != bounds.U.Min || !SupportsRegularStepDrop())
                return false;

            var upperStart = new Point2d(bounds.U.Max, start.Y);
            var tangent = spline.EvaluateJet(interval.Min, SplineKnotSide.Right).FirstDerivative;
            if (!MovesAlong(start, SplineKnotSide.Right) || !MovesAlong(upperStart, SplineKnotSide.Left))
                return false;

            var result = DropRegularStepTrace(spline, interval, [start, upperStart], ReadRegularStepUvTolerance(),
                followKnotLines: false);
            if (result.Curves.Length != 2 || !FollowsSide(result.Curves[0], bounds.U.Min) ||
                !FollowsSide(result.Curves[1], bounds.U.Max))
                return false;
            lower = result.Curves[0];
            upper = result.Curves[1];
            return true;

            bool MovesAlong(Point2d uv, SplineKnotSide sideU)
            {
                var (_, du, dv) = surface.EvaluateWithDerivatives(uv.X, uv.Y, sideU, SplineKnotSide.Left);
                if (!du.Cross(dv).TryNormalizeDirection(out var normal) ||
                    !dv.TryNormalizeDirection(out var along) || !tangent.TryNormalizeDirection(out var direction))
                    return false;
                var angle = Math.Abs(Math.Atan2(normal.Dot(along.Cross(direction)), along.Dot(direction)));
                return Math.Min(angle, Math.PI - angle) <= Math.PI / 36;
            }

            bool FollowsSide(SurfaceCurveDrop drop, double u) =>
                drop.Trace.DomainStart == interval.Min && drop.Trace.DomainEnd == interval.Max &&
                drop.Trace.EvaluateUv(interval.Min).X == u && drop.Trace.EvaluateUv(interval.Max).X == u;
        }

        internal bool TryDropRegularStepBoundary(BSplineCurve spline, ParameterInterval interval, bool providerHasRationalNet,
            out SurfaceCurveDrop drop)
        {
            drop = default;
            if (!SupportsRegularStepDrop())
                return false;

            _useNativeStepOffsetEvaluation = providerHasRationalNet && surface.DegreeU <= 17 && surface.DegreeV <= 17;
            var source = spline.EvaluateJet(interval.Min, SplineKnotSide.Right);
            var uvTolerance = ReadRegularStepUvTolerance();
            if (!surface.TryReadNativeStepMinimizeFeet(source.Position, bounds, Math.Max(tolerance / 100, SurfaceEffectiveZero),
                    providerHasRationalNet, out var feet) || feet.Length == 0 ||
                ReadNativeSeamPoint(interval.Min, feet[0], source, reverseTangent: false).GoodDrop == false)
                return false;

            // This raw branch takes one physical foot, represented by one or two periodic parameters.
            var first = feet[0];
            var starts = new List<Point2d>(feet.Length);
            foreach (var foot in feet)
            {
                if (Math.Abs(Math.IEEERemainder(foot.X - first.X, bounds.Width)) >= uvTolerance.X ||
                    Math.Abs(foot.Y - first.Y) >= uvTolerance.Y)
                    return false;
                foreach (var start in ReadRegularStepSeeds(foot, source.FirstDerivative, uvTolerance.X))
                    if (!starts.Any(prior => Math.Abs(prior.X - start.X) < uvTolerance.X &&
                        Math.Abs(prior.Y - start.Y) < uvTolerance.Y))
                        starts.Add(start);
            }
            var result = DropRegularStepTrace(spline, interval, starts, uvTolerance, followKnotLines: true);
            if (result.Curves.Length != 1 || result.Curves[0].Trace.DomainStart != interval.Min ||
                result.Curves[0].Trace.DomainEnd != interval.Max)
                return false;

            drop = new(result.Curves[0].Trace, result.MaximumDistance, result.MaximumDeviation);
            return true;
        }

        private bool SupportsRegularStepDrop() => IsClosed(alongU: true) &&
            !IsClosed(alongU: false) &&
            !(surface.TryClassifyCollapsedIsocurve(SurfaceParameterAxis.U, bounds.V.Min, out var lowerPole) && lowerPole) &&
            !(surface.TryClassifyCollapsedIsocurve(SurfaceParameterAxis.U, bounds.V.Max, out var upperPole) && upperPole);

        private Vector2d ReadRegularStepUvTolerance()
        {
            // surface/surface/p7.rs::approx_derivative_lengths uses the two left-sided partials.
            ReadOnlySpan<double> stations = [.15, .35, .65, .85];
            var uLength = 0d;
            var vLength = 0d;
            foreach (var u in stations)
            foreach (var v in stations)
            {
                var (_, du, dv) = surface.EvaluateWithDerivatives(bounds.U.Evaluate(u), bounds.V.Evaluate(v),
                    SplineKnotSide.Left, SplineKnotSide.Left);
                uLength += du.Length;
                vLength += dv.Length;
            }
            return new(tolerance / (uLength / 16 + 1), tolerance / (vLength / 16 + 1));
        }

        // intersect/surface_drop_lib/p1.rs::DropPt::is_moving_along_boundary, U branch.
        // A seam-parallel departure supplies both starts even when the full edge leaves the seam.
        private Point2d[] ReadRegularStepSeeds(Point2d uv, Vector3d tangent, double seamTolerance)
        {
            var nearLow = Math.Abs(uv.X - bounds.U.Min) <= seamTolerance;
            var nearHigh = Math.Abs(uv.X - bounds.U.Max) <= seamTolerance;
            if (!nearLow && !nearHigh)
                return [uv];

            var low = uv.X < bounds.U.Midpoint;
            var opposite = new Point2d(low ? bounds.U.Max : bounds.U.Min, uv.Y);
            var motion = Motion(uv, low, out var angleToNormal);
            if (motion == SeamStartMotion.Inside && Motion(opposite, !low, out var other) == SeamStartMotion.Inside &&
                Math.Abs(angleToNormal - Math.PI / 2) >= Math.Abs(other - Math.PI / 2))
                motion = SeamStartMotion.Outside;
            return motion switch
            {
                SeamStartMotion.Inside => [uv],
                SeamStartMotion.Outside => [opposite],
                _ => [new(bounds.U.Min, uv.Y), new(bounds.U.Max, uv.Y)],
            };

            SeamStartMotion Motion(Point2d position, bool fromLow, out double normalAngle)
            {
                const double limit = Math.PI / 36;
                normalAngle = 0;
                var sideU = fromLow ? SplineKnotSide.Right : SplineKnotSide.Left;
                var (_, _, dv) = surface.EvaluateWithDerivatives(position.X, position.Y, sideU, SplineKnotSide.Left);
                if (dv.LengthSquared < SurfaceEffectiveZero * SurfaceEffectiveZero ||
                    tangent.LengthSquared < SurfaceEffectiveZero * SurfaceEffectiveZero ||
                    !surface.TryEvaluateNormal(position.X, position.Y, out var normal, sideU, SplineKnotSide.Left))
                    return SeamStartMotion.Along;

                normalAngle = ReadNativeDropAngle(normal, tangent);
                var angle = Math.Atan2(normal.Dot(dv.Cross(tangent)), dv.Dot(tangent));
                if (-Math.PI + limit < angle && angle < -limit)
                    return fromLow ? SeamStartMotion.Inside : SeamStartMotion.Outside;
                if (limit < angle && angle < Math.PI - limit)
                    return fromLow ? SeamStartMotion.Outside : SeamStartMotion.Inside;
                return SeamStartMotion.Along;
            }
        }

        private enum SeamStartMotion { Inside, Outside, Along }

        private NativeScheduledDrop DropRegularStepTrace(BSplineCurve spline, ParameterInterval interval,
            IReadOnlyList<Point2d> starts, Vector2d uvTolerance, bool followKnotLines, bool closedU = true)
        {
            return ScheduleNativeOrdinaryDrop(interval, starts, closedU, false, false, ReadIso,
                () => BuildNativeDropCache(spline, tolerance / 2), Next,
                () => new NativeRegularSeamWriter(this, surface, curve, bounds, tolerance, uvTolerance,
                    cancellationToken, followKnotLines),
                Measure);

            NativeScheduledIso ReadIso(Point2d uv) => surface.TryDropIsoCurve(spline, uv, tolerance, out var iso, interval, bounds)
                ? new(true, iso.Trace, iso.MaximumSampledDistance, iso.MaximumSampledDeviation) : default;

            NativePointStatus Next(NativeSeamPoint point, double t, out NativeSeamPoint end) =>
                TryNextNativeSeamPoint(point, t, closedU: true, out end, checkSeamJump: closedU);

            (double Distance, double Deviation) Measure(CurveOnSurface trace)
            {
                try
                {
                    var range = new ParameterInterval(trace.DomainStart, trace.DomainEnd);
                    var gap = trace.EstimateMaximumDeviationTo(spline, range, range,
                        new(SampleCount: 20, DistanceTolerance: tolerance));
                    return (Math.Abs(gap.NormalWitness.SignedNormalDistance), gap.LateralWitness.LateralDeviation);
                }
                catch (ArithmeticException)
                {
                    // p3.rs::uv_curve_gap records zeros after a recoverable measurement failure.
                    return default;
                }
            }
        }
    }
}
