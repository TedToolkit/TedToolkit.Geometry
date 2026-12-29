// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Ports the ordinary bounded-spline walk in intersect/surface_drop_lib/p3.rs::drop_curve_base_in.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private sealed partial class CurveDropTrace
    {
        private const double NativeScheduleZero = 1e-12;
        private const double NativeScheduleParameterZero = 1.2e-8;
        private const double NativeScheduleDerivativeJump = 1e-6;
        private const int NativeScheduleDepth = 64;
        private const int NativeScheduleSpanRestartLimit = 128;

        private readonly record struct NativeScheduledDrop(SurfaceCurveDrop[] Curves, double MaximumDistance,
            double MaximumDeviation);

        private readonly record struct NativeScheduledAccuracy(bool Passes, double Distance, double Deviation);

        private readonly record struct NativeScheduledIso(bool Successful, CurveOnSurface? Curve, double Distance,
            double Deviation);

        private readonly record struct NativePendingSpan(double QueuedStart, NativeSeamPoint End);

        private delegate NativePointStatus NativeNextDropPoint(NativeSeamPoint start, double parameter,
            out NativeSeamPoint end);

        /// <summary>Owns one start solution's bounded Hermite polygon and the pinned span geometry callbacks.</summary>
        private abstract class NativeSeamCurveWriter
        {
            // The callback resolves only an actual crossed C0 carrier knot line. A smooth line
            // and either terminal carrier seam have no crossing event in the ordinary drop.
            public abstract NativeSeamPoint? FindKnotLineCrossing(NativeSeamPoint start, NativeSeamPoint end);

            // This mutates both end tangents before evaluating the span. A rejected attempt
            // still retains the revised start tangent, as in DropPt::fix_boundary_tangents.
            public abstract void FixBoundaryTangents(ref NativeSeamPoint start, ref NativeSeamPoint end);

            // DropPt::test_span_accuracy. The scheduler applies the short-span rule afterward.
            public abstract NativeScheduledAccuracy TestAccuracy(NativeSeamPoint start, NativeSeamPoint end);

            // A pending polygon with at least two break values can extend its last knot when
            // the walk exits the chart close enough to the requested end.
            public abstract bool HasSpan { get; }
            public abstract bool HasFlushedCurve { get; }
            public abstract void ExtendLastKnot(double parameter);

            // Add and Flush report the boundary-move budget spent on that operation. A
            // refusal must propagate as an error. Flush emits traces in append order.
            public abstract double Add(NativeSeamPoint start, NativeSeamPoint end, double remainingDeviation);
            public abstract (CurveOnSurface[] Curves, double Spent) Flush(double remainingDeviation);
        }

        /// <summary>Schedules the pinned whole drop for a nonpolar carrier with bounded B-spline fix-up.</summary>
        /// <param name="interval">The original source edge interval.</param>
        /// <param name="starts">Every native starting foot in native solution order, already selected by the caller.</param>
        /// <param name="closedU">Whether the native ordinary drop treats the natural U domain as closed.</param>
        /// <param name="closedV">Whether the native ordinary drop treats the natural V domain as closed.</param>
        /// <param name="keepAll">Whether the pinned drop may admit an approximate endpoint.</param>
        /// <param name="readIso">Attempts the native iso shortcut, including its own chart and start tolerance.</param>
        /// <param name="buildCurveCache">Builds the ordered tessellated Bézier leaf intervals once, at the owner fit zone.</param>
        /// <param name="nextPoint">Runs GetNextPoint on the fixed working chart, forwarding cancellation.</param>
        /// <param name="beginCurve">Provides a fresh transactional span writer for every attempted start.</param>
        /// <param name="measure">Measures a flushed trace with the pinned UV-curve gap calculation.</param>
        /// <remarks>
        /// Use with ordinary DropCurve's split-at-seams flag false. The bounded fix-up in this
        /// path disables the lead and tail clamped-sliver stretching. A clipped or procedural
        /// drop has a separate state machine. The native span_proved_off veto applies only to
        /// a sphere, and the scheduler's caller has already classified the carrier as nonpolar.
        /// </remarks>
        private NativeScheduledDrop ScheduleNativeOrdinaryDrop(ParameterInterval interval, IReadOnlyList<Point2d> starts,
            bool closedU, bool closedV, bool keepAll, Func<Point2d, NativeScheduledIso> readIso,
            Func<IReadOnlyList<ParameterInterval>> buildCurveCache,
            NativeNextDropPoint nextPoint, Func<NativeSeamCurveWriter> beginCurve,
            Func<CurveOnSurface, (double Distance, double Deviation)> measure)
        {
            var traces = new List<CurveOnSurface>();
            var maximumDistance = 0d;
            var maximumDeviation = 0d;
            var natural = surface.ActiveSurfaceBounds;
            var seedTolerance = NativeScheduleParameterZero * (1.0 + Math.Min(bounds.Width, bounds.Height));
            IReadOnlyList<ParameterInterval>? cache = null;

            foreach (var uv in starts)
            {
                var previousDistance = maximumDistance;
                var previousDeviation = maximumDeviation;
                if (!bounds.Contains(uv, seedTolerance))
                    continue;

                var iso = readIso(uv);
                if (iso.Successful)
                {
                    if (iso.Curve is not null)
                        traces.Add(iso.Curve);
                    Accumulate(iso.Distance, iso.Deviation);
                    continue;
                }

                var writer = beginCurve();
                cache ??= buildCurveCache();
                var start = default(NativeSeamPoint) with { Parameter = interval.Min, Uv = uv };
                var end = default(NativeSeamPoint);
                var haveStartTangent = false;
                var abandonStart = false;
                var stopWalking = false;

                foreach (var leaf in cache)
                {
                    if (leaf.Max <= start.Parameter)
                        continue;

                    var span = leaf.Min > start.Parameter ? new ParameterInterval(start.Parameter, leaf.Max) : leaf;
                    if (interval.IsDisjointFrom(span))
                        continue;
                    if (!span.IsContainedBy(interval, NativeScheduleZero))
                    {
                        if (!span.TryIntersect(interval, out var clipped) || curve.ApproximateLength(5, clipped) < tolerance)
                            continue;
                        span = clipped;
                    }

                    start = start with { Parameter = span.Min };
                    var spanMaximum = span.Max;
                    var restarts = 0;
                    while (start.Parameter < spanMaximum - NativeScheduleZero)
                    {
                        var ahead = curve.EvaluateJet(start.Parameter, SplineKnotSide.Right);
                        start = start with { Source = ahead };
                        if (!haveStartTangent)
                        {
                            start = ReadNativeSeamPoint(start.Parameter, start.Uv, ahead, reverseTangent: false);
                            Accumulate(Math.Abs(start.Distance), start.Deviation);
                        }

                        if (haveStartTangent)
                        {
                            var behind = curve.EvaluateJet(start.Parameter, SplineKnotSide.Left).FirstDerivative;
                            var forward = ahead.FirstDerivative;
                            if (behind.Subtract(forward).Length > NativeScheduleDerivativeJump * Math.Max(behind.Length, forward.Length))
                            {
                                try
                                {
                                    var again = ReadNativeSeamPoint(start.Parameter, start.Uv, ahead, reverseTangent: false);
                                    if (again.OnBoundary != true)
                                        start = start with { Rate = again.Rate };
                                }
                                catch (ArithmeticException)
                                {
                                    // A failed reread leaves the walked tangent in place.
                                }
                            }
                        }

                        var endpointStatus = nextPoint(start, spanMaximum, out end);
                        if (endpointStatus == NativePointStatus.Success)
                            Accumulate(Math.Abs(end.Distance), end.Deviation);
                        endpointStatus = AcceptEndpoint(endpointStatus, ref end);
                        if (endpointStatus != NativePointStatus.Success)
                        {
                            if (endpointStatus == NativePointStatus.OutsideOfDomain && start.OnBoundary == true &&
                                start.LeavingDomain == true && writer.HasSpan &&
                                curve.ApproximateLength(5, new(start.Parameter, interval.Max)) < tolerance)
                            {
                                var endGap = start.LiftedPoint.OffsetFrom(curve.Evaluate(interval.Max)).Length;
                                if (endGap < tolerance)
                                    writer.ExtendLastKnot(interval.Max);
                                else if (writer.HasFlushedCurve)
                                    abandonStart = true;
                                stopWalking = true;
                                break;
                            }
                            abandonStart = true;
                            break;
                        }

                        var pending = new Stack<NativePendingSpan>();
                        pending.Push(new(start.Parameter, end));
                        var stalled = 0;
                        while (pending.TryPeek(out var queued))
                        {
                            cancellationToken.ThrowIfCancellationRequested();

                            // For an ordinary drop the stack restores only the parameter,
                            // UV point and tangent, and the deep knot-line flags.
                            var saved = queued.End;
                            end = end with
                            {
                                Parameter = saved.Parameter,
                                Uv = saved.Uv,
                                Rate = saved.Rate,
                                OnKnotLineU = saved.OnKnotLineU,
                                OnKnotLineV = saved.OnKnotLineV,
                            };
                            if (queued.QueuedStart != start.Parameter && CrossesClosedSeam(start, end))
                            {
                                var redropped = nextPoint(start, saved.Parameter, out var redrop);
                                if (AcceptEndpoint(redropped, ref redrop) == NativePointStatus.Success)
                                    end = redrop;
                            }

                            if (writer.FindKnotLineCrossing(start, end) is { } crossing &&
                                !CrossingLeavesSliver(start.Uv, end.Uv, crossing.Uv))
                            {
                                EnsureStackRoom(pending.Count);
                                end = crossing;
                                Accumulate(end.Distance, end.Deviation);
                                pending.Push(new(start.Parameter, end));
                                continue;
                            }

                            writer.FixBoundaryTangents(ref start, ref end);
                            var accuracy = writer.TestAccuracy(start, end);
                            var spanPasses = accuracy.Passes || (!CrossesClosedSeam(start, end) &&
                                Math.Abs(end.Parameter - start.Parameter) < interval.Length / 8000.0);
                            if (spanPasses)
                            {
                                Accumulate(accuracy.Distance, accuracy.Deviation);
                                maximumDeviation += writer.Add(start, end, tolerance - maximumDeviation);
                                stalled = Math.Abs(end.Parameter - start.Parameter) > 0.0 ? 0 : stalled + 1;
                                if (stalled > NativeScheduleDepth)
                                    throw new ArithmeticException("The ordinary surface drop did not advance past its pending span.");

                                start = end with { FromLeftU = end.FromLeftU == false, FromLeftV = end.FromLeftV == false };
                                haveStartTangent = true;
                                if (start.OnKnotLineU == true || start.OnKnotLineV == true)
                                    start = ReadNativeSeamPoint(start.Parameter, start.Uv, SplineKnotSide.Right);

                                pending.Pop();
                                continue;
                            }

                            // GetNextPoint's raw result is used for split candidates. The
                            // outer endpoint policy is deliberately applied only for knots and redrops.
                            var foundSplit = false;
                            for (var attempt = 0; attempt < 6; attempt++)
                            {
                                var middle = (start.Parameter + end.Parameter) / 2.0;
                                var splitStatus = nextPoint(start, middle, out end);
                                if (splitStatus == NativePointStatus.Success)
                                {
                                    foundSplit = true;
                                    break;
                                }
                            }
                            if (!foundSplit)
                            {
                                abandonStart = true;
                                break;
                            }

                            Accumulate(end.Distance, end.Deviation);
                            EnsureStackRoom(pending.Count);
                            pending.Push(new(start.Parameter, end));
                        }

                        if (abandonStart)
                            break;
                        if (start.Parameter < spanMaximum - NativeScheduleZero && ++restarts >= NativeScheduleSpanRestartLimit)
                            throw new ArithmeticException("The ordinary surface drop exceeded its curve-cache span restart limit.");
                    }

                    if (abandonStart || stopWalking)
                        break;
                }

                if (abandonStart)
                {
                    maximumDistance = previousDistance;
                    maximumDeviation = previousDeviation;
                    continue;
                }

                var (built, spent) = writer.Flush(tolerance - maximumDeviation);
                traces.AddRange(built);
                maximumDeviation += spent;
            }

            if (traces.Count == 0)
                return new([], 0.0, 0.0);

            var result = new List<SurfaceCurveDrop>(traces.Count);
            foreach (var trace in traces)
            {
                var measured = measure(trace);
                Accumulate(measured.Distance, measured.Deviation);
                result.Add(new(trace, measured.Distance, measured.Deviation));
            }
            if (!keepAll && result.Count > 1 && (maximumDistance > tolerance || maximumDeviation > tolerance))
            {
                maximumDistance = maximumDeviation = 0.0;
                result.RemoveAll(item => !(item.MaximumSampledDistance < tolerance));
                foreach (var item in result)
                    Accumulate(item.MaximumSampledDistance, item.MaximumSampledDeviation);
            }
            return new([.. result], maximumDistance, maximumDeviation);

            NativePointStatus AcceptEndpoint(NativePointStatus status, ref NativeSeamPoint endpoint)
            {
                var atEnd = Math.Abs(endpoint.Parameter - interval.Min) < NativeScheduleZero ||
                    Math.Abs(endpoint.Parameter - interval.Max) < NativeScheduleZero;
                if (endpoint.LeavingDomain != false && !atEnd)
                    return NativePointStatus.OutsideOfDomain;
                if (keepAll && (status is NativePointStatus.NotConverging or NativePointStatus.NotWithinTolerance) &&
                    endpoint.Deviation < tolerance)
                {
                    endpoint = endpoint with { GoodDrop = true };
                    return NativePointStatus.Success;
                }
                return status;
            }

            bool CrossesClosedSeam(NativeSeamPoint a, NativeSeamPoint b) =>
                (closedU && Math.Abs(b.Uv.X - a.Uv.X) > natural.Width / 2.0) ||
                (closedV && Math.Abs(b.Uv.Y - a.Uv.Y) > natural.Height / 2.0);

            void Accumulate(double distance, double deviation)
            {
                if (maximumDistance < distance)
                    maximumDistance = distance;
                if (maximumDeviation < deviation)
                    maximumDeviation = deviation;
            }

            void EnsureStackRoom(int depth)
            {
                if (depth >= NativeScheduleDepth)
                {
                    if (_useNativeRestrictedChart)
                        throw new NativeRestrictedSpanDepthException();
                    throw new ArithmeticException("The ordinary surface drop exceeded its pending span depth.");
                }
            }
        }
    }
}
