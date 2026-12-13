// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the iso-first and forward start tape in intersect/surface_drop_curve.rs::{boundary_start_points,trace_curve_2_in}.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal SurfaceCurveDrop[] DropNativeClippedSeamRuns(BSplineCurve spline, ParameterInterval interval, double zone,
        double surfaceZone) => new CurveDropTrace(this, spline, zone, ActiveSurfaceBounds, trim: true)
            .DropNativeClippedSeamRuns(spline, interval, surfaceZone);

    private sealed partial class CurveDropTrace
    {
        internal SurfaceCurveDrop[] DropNativeClippedSeamRuns(BSplineCurve spline, ParameterInterval interval, double surfaceZone) =>
            TryDropNativeClippedSeamRuns(spline, interval, surfaceZone, hasOwner: true, readOrdinary: null, out var result)
                ? result : [];

        private bool TryDropNativeClippedSeamRuns(BSplineCurve spline, ParameterInterval interval, double surfaceZone,
            bool hasOwner, ReadClippedOrdinary? readOrdinary, out SurfaceCurveDrop[] result)
        {
            result = [];
            if (_dropKnotLines.Length != 1 || !_dropKnotLines[0].AlongU || !IsClosed(alongU: true) || IsClosed(alongU: false))
                return false;

            cancellationToken.ThrowIfCancellationRequested();
            var breaks = ReadNativeClippedBreaks(spline, interval);
            if (breaks[0] != interval.Min || breaks[^1] != interval.Max)
                return false;

            var output = new List<SurfaceCurveDrop>();
            var pending = new List<(Point2d Start, ParameterInterval Piece)>();
            for (var i = 1; i < breaks.Count; i++)
            {
                var piece = new ParameterInterval(breaks[i - 1], breaks[i]);
                if (piece.Length == 0)
                    continue;
                if (!TryReadNormal(piece.Midpoint, tolerance, out _))
                    return false;
                if (!surface.TryReadNativeClippedPointFeet(spline.Evaluate(piece.Min), bounds, SurfacePointQuery.Intersect,
                        surfaceZone, tolerance, hasOwner, out var starts) || starts.Length != 2)
                    return false;
                foreach (var uv in starts)
                {
                    var knotStart = SnapPointToKnots(uv);
                    if (surface.TryDropIsoCurve(spline, knotStart, tolerance, out var iso, piece, bounds))
                    {
                        for (var end = i + 1; end < breaks.Count; end++)
                        {
                            if (!surface.TryDropIsoCurve(spline, knotStart, tolerance, out var extension,
                                    new(piece.Min, breaks[end]), bounds))
                                break;
                            iso = extension;
                        }
                        output.Add(iso);
                        continue;
                    }
                    if (TryFollowClippedStart(piece, knotStart, out var selected) &&
                        !pending.Any(start => start.Start.OffsetFrom(selected).LengthSquared < SurfaceEffectiveZero))
                        pending.Add((selected, piece));
                }
            }

            // The base trace owns a shared point buffer. Ordinary success deliberately leaves
            // the pushed TracePoint in it, which also affects a later fallback at the same clock.
            var points = new List<NativeClippedTracePoint>();
            foreach (var (start, piece) in pending)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (readOrdinary is null)
                {
                    // The STEP caller presents the authored longest run. Retain its existing
                    // scheduled path while the public entry ports the complete ordered trace.
                    var crease = _dropKnotLines[0].Coordinate;
                    var u = start.X > crease ? new ParameterInterval(crease, bounds.U.Max) : new(bounds.U.Min, crease);
                    var oldChart = new Bounds2d(u, bounds.V);
                    var oldTracer = new CurveDropTrace(surface, spline, tolerance, oldChart, trim: false, cancellationToken);
                    var oldResult = oldTracer.DropNativeScheduleOnChart(spline, piece, start);
                    if (oldResult.Curves.Length == 1)
                        output.Add(new(oldResult.Curves[0].Trace, oldResult.MaximumDistance, oldResult.MaximumDeviation));
                    continue;
                }

                if (!TryReadNativeClippedTracePoint(piece, piece.Min, start, out var point))
                    return false;
                points.Add(point);
                var domain = surface.GetDomainWithContinuity(SurfaceContinuityLevel.G1, start, point.Rate);
                if (!bounds.TryIntersect(domain, out var chart) || !(chart.Width > 0.0 && chart.Height > 0.0))
                    return false;
                var status = readOrdinary(spline, piece, chart, tolerance, cancellationToken, out var ordinary);
                if (status == ClippedOrdinaryStatus.Unsupported)
                    return false;
                if (status == ClippedOrdinaryStatus.Completed && ordinary.Curves.Length is 1 or 2)
                {
                    var chosen = ordinary.Curves[0];
                    if (ordinary.Curves.Length == 2 &&
                        StartDifference(chosen, start) >= StartDifference(ordinary.Curves[1], start))
                        chosen = ordinary.Curves[1];
                    output.Add(new(chosen.Trace, ordinary.Distance, ordinary.Deviation));
                    continue;
                }
                var fallback = new CurveDropTrace(surface, spline, tolerance, chart, trim: true, cancellationToken,
                    curveIsOnSurface: true);
                if (!fallback.TryFinishNativeClippedFallback(spline, interval, piece, bounds, points, out var clipped))
                    return false;
                output.Add(clipped);
                points.Clear();
            }
            if (output.Count == 0)
                return false;
            result = [.. output];
            return true;

            static double StartDifference(SurfaceCurveDrop candidate, Point2d origin) =>
                candidate.Trace.EvaluateUv(candidate.Trace.DomainStart).DistanceTo(origin);

            bool TryFollowClippedStart(ParameterInterval piece, Point2d uv, out Point2d selected)
            {
                selected = uv;
                if (!TryReadNormal(piece.Evaluate(.001), SurfaceEffectiveZero, out var nearby))
                    return false;
                var representative = nearby[0];
                if (nearby.Length > 1)
                {
                    var jumpsU = false;
                    for (var i = 1; i < nearby.Length; i++)
                        jumpsU |= Math.Abs(nearby[i].X - nearby[i - 1].X) > SurfaceEffectiveZero;
                    var found = false;
                    var parameterSample = default(Point3d);
                    for (var probe = 1; probe < 20; probe++)
                    {
                        var parameter = piece.Evaluate(.05 * probe);
                        if (!TryReadNormal(parameter, SurfaceEffectiveZero, out var next))
                            break;
                        if (next.Length != 1)
                            continue;
                        if (jumpsU && Math.Abs(uv.X - next[0].X) > .5 * bounds.Width)
                            selected = AcrossSeam(uv);
                        parameterSample = spline.Evaluate(parameter);
                        found = true;
                        break;
                    }
                    if (!found)
                        return false;
                    // The pinned selector initializes the L1 gate from the 3D probe.
                    var distance = Math.Abs(selected.X - parameterSample.X) + Math.Abs(selected.Y - parameterSample.Y);
                    for (var i = 1; i < nearby.Length; i++)
                    {
                        var candidate = nearby[i];
                        var candidateDistance = Math.Abs(selected.X - candidate.X) + Math.Abs(selected.Y - candidate.Y);
                        if (candidateDistance >= distance)
                            continue;
                        distance = candidateDistance;
                        representative = candidate;
                    }
                }
                else if (Math.Abs(uv.X - representative.X) > .5 * bounds.Width)
                    selected = AcrossSeam(uv);
                return Math.Abs(selected.X - representative.X) >= SurfaceEffectiveZero ||
                    Math.Abs(selected.Y - representative.Y) >= SurfaceEffectiveZero;

                Point2d AcrossSeam(Point2d point)
                {
                    var (directions, other) = surface.FindSeam(point, surfaceZone);
                    return directions == SurfaceSeamDirections.U && other.Length == 1 ? other[0] : point;
                }
            }

            Point2d SnapPointToKnots(Point2d point) => new(Snap(surface.KnotsU, point.X), Snap(surface.KnotsV, point.Y));

            static double Snap(ReadOnlySpan<double> knots, double coordinate)
            {
                foreach (var knot in knots)
                    if (Math.Abs(knot - coordinate) <= 1e-8)
                        return knot;
                return coordinate;
            }

            bool TryReadNormal(double parameter, double callerZone, out Point2d[] feet)
            {
                var target = spline.Evaluate(parameter);
                if (surface.TryReadNativeClippedPointFeet(target, bounds, SurfacePointQuery.Normal, surfaceZone,
                        callerZone, hasOwner, out feet))
                    return feet.Length != 0;
                if (!surface.TryReadNativeClippedTriangleSeed(target, bounds, SurfacePointQuery.Normal, surfaceZone, out var guess))
                    return false;

                if (TryLocalNormal(guess, out var uv))
                    return surface.TryReadNativeClippedNormalResult(target, bounds, uv, callerZone, out feet);

                var rough = surface.ReadControlNetPointSeed(target, bounds);
                if (!surface.TryRefineNativeClippedNormalGrid(target, bounds, guess, rough.IndexU, rough.IndexV, out var retry) ||
                    !TryLocalNormal(retry, out uv))
                    return false;
                return surface.TryReadNativeClippedNormalResult(target, bounds, uv, callerZone, out feet);

                bool TryLocalNormal(Point2d at, out Point2d solved)
                {
                    if (surface.TryReadNativeClippedNormalUExit(target, bounds, at, surfaceZone, hasOwner, out solved))
                        return true;
                    if (!surface.TrySolvePointFromSeed(target, at, SurfacePointQuery.Normal, callerZone, bounds, out var local))
                        return false;
                    solved = local.Parameters;
                    return bounds.U.Min < solved.X && solved.X < bounds.U.Max &&
                        bounds.V.Min < solved.Y && solved.Y < bounds.V.Max;
                }
            }
        }

        private NativeScheduledDrop DropNativeScheduleOnChart(BSplineCurve spline, ParameterInterval piece, Point2d start)
        {
            var (uLength, vLength) = surface.EstimateDerivativeLengths();
            var uvTolerance = new Vector2d(tolerance / (1 + uLength), tolerance / (1 + vLength));
            var closedU = IsClosed(alongU: true);
            return ScheduleNativeOrdinaryDrop(piece, [start], closedU, false, false, _ => default,
                () => BuildNativeDropCache(spline, tolerance / 2), Next,
                () => new NativeRegularSeamWriter(this, surface, spline, bounds, tolerance, uvTolerance, cancellationToken), Measure);

            NativePointStatus Next(NativeSeamPoint point, double parameter, out NativeSeamPoint end) =>
                TryNextNativeSeamPoint(point, parameter, closedU, out end);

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
                    return default;
                }
            }
        }
    }
}
