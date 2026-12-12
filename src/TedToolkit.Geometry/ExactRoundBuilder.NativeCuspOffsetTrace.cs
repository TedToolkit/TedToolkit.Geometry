// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the ordinary constant-radius fillet trace and its held end capture.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    // The trace starts from the prepared fillet through points. The
    // two carriers are exact offset copies with their original charts, and
    // the output precedes c5_undo_reversal.
    private static bool TryTraceNativeCuspOffset(NativeCuspOffsetCarrier first, NativeCuspOffsetCarrier second,
        Point2d firstStart, Point2d secondStart, Point2d firstEnd, Point2d secondEnd, double tolerance, double angleTolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out RebuiltRoundRails? rails)
    {
        rails = null;
        if (first.Zero is not { } firstZero || second.Zero is not { } secondZero ||
            !TryReadNativeCuspStart(first, second, firstStart, secondStart, firstEnd, tolerance, cancellationToken, out var start) ||
            !TryReadNativeCuspOffsetPoint(first, second, firstEnd, secondEnd, null, 1,
                tolerance, cancellationToken, out var terminal))
            return false;

        var direction = 1d;
        if (terminal.Center.OffsetFrom(start.Center).Dot(start.Derivative) < -NativeCuspTraceZero)
        {
            direction = -1;
            start = Reverse(start);
            terminal = Reverse(terminal);
        }

        if (!TryTraceNativeCuspStations(start, tolerance, angleTolerance, ComputeNext, CaptureEnd,
                cancellationToken, out var stations))
            return false;
        return TryFlushNativeCuspRolloverTrace(stations, firstZero, secondZero, SolveMidpoint, cancellationToken, out rails,
            first, second);

        bool ComputeNext(NativeCuspOffsetStation at, double step, out NativeCuspTraceTrial trial)
        {
            trial = default;
            if (!TryStepNativeCuspOffsets(first, second, at, step, tolerance, cancellationToken, out var a, out var b) ||
                !TryReadNativeCuspOffsetPoint(first, second, a, b, at.Derivative, direction,
                    tolerance, cancellationToken, out var next))
                return true;
            var distance = next.Center.OffsetFrom(at.Center).Length;
            if (distance < .5 * Math.Abs(step) ||
                a.OffsetFrom(at.FirstRail.Uv).Dot(at.FirstRail.Derivative) < 0)
                return true;
            var angle = NativeCuspAngle(at.Derivative, next.Derivative);
            trial = trial with { Angle = angle };
            if (angle > angleTolerance && step > NativeCuspTraceZero * 1000 &&
                distance > NativeCuspTraceZero * 1000 * (1 + next.Center.MaximumMagnitude))
                return true;

            // ComputeNextPoint tests the cubic rails with both offsets at zero.
            // Their UV stations and derivatives still come from the offset solve.
            var tol2 = tolerance * tolerance;
            var firstHeld = at.Parameter == 0 ? first : default;
            var secondHeld = at.Parameter == 0 ? second : default;
            if (!ReadDeviation(firstZero, first.Chart, at.FirstRail, next.FirstRail, step, tol2, out var d0, firstHeld) ||
                !ReadDeviation(secondZero, second.Chart, at.SecondRail, next.SecondRail, step, tol2, out var d1, secondHeld))
                return true;
            trial = new(next with { Parameter = at.Parameter + step }, true, false, false, Math.Sqrt(Math.Max(d0, d1)), angle);
            return true;
        }

        NativeCuspTraceTarget CaptureEnd(NativeCuspOffsetStation from, NativeCuspOffsetStation next)
        {
            var dt = next.Parameter - from.Parameter;
            var curve = new HermiteCurve3d(from.Center, from.Derivative.Scale(dt), next.Center, next.Derivative.Scale(dt));
            var chord = next.Center.OffsetFrom(from.Center);
            var gap = chord.MaximumMagnitude;
            var tilt = Math.Max(from.NormalAngle, next.NormalAngle);
            var zone = tilt > 0 ? tolerance / Math.Max(.001, Math.Tan(tilt / 2)) : tolerance;
            if (!curve.GetBounds().Expand(2 * zone + gap / 4).Contains(terminal.Center) ||
                !WithinUvSpan(from.FirstRail, next.FirstRail, terminal.FirstRail.Uv, dt) ||
                !WithinUvSpan(from.SecondRail, next.SecondRail, terminal.SecondRail.Uv, dt) ||
                BSplineCurve.SolveLocalPointExtremum(curve, terminal.Center, .5,
                    new(CurvePointQuery.Closest), new(0, 1)) is not { } near)
                return new(next, false);
            var t = near.Parameters.Min;
            var opposite = near.Distance <= zone && terminal.Derivative.Dot(curve.EvaluateJet(t).FirstDerivative) < 0;
            if (!opposite && (!(NativeCuspTraceZero < t && t < 1 - NativeCuspTraceZero) || near.Distance > gap / 2))
                return new(next, false);

            var realStep = terminal.Center.OffsetFrom(from.Center).Length / chord.Length * dt;
            return new(terminal with { Parameter = from.Parameter + realStep }, true);
        }

        NativeCuspOffsetStation? SolveMidpoint(NativeCuspOffsetStation a, NativeCuspOffsetStation b)
        {
            var origin = new Point3d(.5 * a.Center.X + .5 * b.Center.X, .5 * a.Center.Y + .5 * b.Center.Y,
                .5 * a.Center.Z + .5 * b.Center.Z);
            var tangent = a.Derivative.Scale(.5).Add(b.Derivative.Scale(.5));
            if (!tangent.TryNormalizeDirection(out var normal) ||
                !TrySolveNativeCuspOffsetPlane(first, second, origin, normal,
                    Average(a.FirstRail.Uv, b.FirstRail.Uv), Average(a.SecondRail.Uv, b.SecondRail.Uv),
                    tolerance, cancellationToken, out var u, out var v) ||
                !TryReadNativeCuspOffsetPoint(first, second, u, v, a.Derivative, direction,
                    tolerance, cancellationToken, out var middle))
                return null;
            return middle;
        }

        static Point2d Average(Point2d a, Point2d b) => new(.5 * a.X + .5 * b.X, .5 * a.Y + .5 * b.Y);

        static NativeCuspOffsetStation Reverse(NativeCuspOffsetStation station) => station with
        {
            Derivative = station.Derivative.Scale(-1),
            FirstRail = station.FirstRail with { Derivative = new(-station.FirstRail.Derivative.X, -station.FirstRail.Derivative.Y) },
            SecondRail = station.SecondRail with { Derivative = new(-station.SecondRail.Derivative.X, -station.SecondRail.Derivative.Y) },
        };
    }

    private static bool ReadDeviation(ISurface3d zero, Bounds2d chart, NativeCuspRailStation a,
        NativeCuspRailStation b, double dt, double toleranceSquared, out double largest,
        NativeCuspOffsetCarrier heldStart)
    {
        largest = 0;
        var uv = NativeCuspUvHermite(a, b, dt);
        // The span's CrvOnSurf endpoint takes the same continued side as the
        // solver. Interior UV samples in the original chart use its own span.
        var (p, pu, pv) = TryEvaluatePreparedCuspBoundary(heldStart, a.Uv, out var startJet)
            ? (startJet.Position, startJet.DerivativeU, startJet.DerivativeV)
            : zero.EvaluateWithDerivatives(a.Uv.X, a.Uv.Y);
        var (q, qu, qv) = zero.EvaluateWithDerivatives(b.Uv.X, b.Uv.Y);
        var start = pu.Scale(a.Derivative.X * dt).Add(pv.Scale(a.Derivative.Y * dt));
        var end = qu.Scale(b.Derivative.X * dt).Add(qv.Scale(b.Derivative.Y * dt));
        var rail = new HermiteCurve3d(p, start, q, end);
        foreach (var t in (ReadOnlySpan<double>)[.5, .17, .83, .33, .67])
        {
            var guess = uv.Evaluate(t);
            var point = zero.Evaluate(chart.U.Clamp(guess.X), chart.V.Clamp(guess.Y));
            var error = point.OffsetFrom(rail.Evaluate(t)).LengthSquared;
            if (error > toleranceSquared && dt > 100 * NativeCuspTraceZero)
                return false;
            largest = Math.Max(largest, error);
        }
        return true;
    }

    private static bool WithinUvSpan(NativeCuspRailStation a, NativeCuspRailStation b, Point2d target, double step)
    {
        var box = NativeCuspUvHermite(a, b, step).GetBounds();
        var diagonal = box.Max.OffsetFrom(box.Min).Length / 100;
        return box.X.Expand(Math.Max(box.X.Length, diagonal)).Contains(target.X) &&
            box.Y.Expand(Math.Max(box.Y.Length, diagonal)).Contains(target.Y);
    }

    private static HermiteCurve3d NativeCuspUvHermite(NativeCuspRailStation a, NativeCuspRailStation b, double dt) =>
        new(new(a.Uv.X, a.Uv.Y, 0), new(a.Derivative.X * dt, a.Derivative.Y * dt, 0),
            new(b.Uv.X, b.Uv.Y, 0), new(b.Derivative.X * dt, b.Derivative.Y * dt, 0));
}
