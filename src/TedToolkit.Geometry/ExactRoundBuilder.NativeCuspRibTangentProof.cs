// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend/fillet_geom/tangent_end_rib/certificate.rs::{first_span_bound,
// near_bound,fixed_ring,moving_bands,one_sign,near_errors}. This radius-constant
// lip has order two, linear sections and no standoff.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private delegate bool ReadNativeCuspRibAbout(RoundedInterval u, RoundedInterval v, Point3d origin,
        out RoundedVector3d position);

    private sealed partial class NativeCuspRibSystem
    {
        private const int Grades = 64;
        private const int RingBoxes = 1 << 12;
        private const int Widenings = 24;
        private const NativeCuspRibBoundKind Open = NativeCuspRibBoundKind.Open;

        private readonly record struct NativeCuspRibFrame(Point3d Origin, Vector3d Normal);

        private readonly record struct NativeCuspRibBand(RoundedInterval T, RoundedInterval Dt, double At,
            RoundedInterval SigmaAt, RoundedInterval CenterAt, RoundedInterval Center, RoundedInterval? Rate,
            RoundedInterval Alpha, double HalfWidth);

        private delegate (RoundedInterval Sigma, RoundedInterval Alpha, double Travel)? NativeCuspRibPlace(
            RoundedInterval t, RoundedInterval offset);

        internal NativeCuspRibBound ReadGradedFirstBound(NativeTangentRibCurves curves, double[] start,
            double t1, double[] y1, double tolerance, Func<double, double[], double[]?> solve, Bounds2d endDomain,
            ReadNativeCuspRibAbout filletAbout, ReadNativeCuspRibAbout endAbout, CancellationToken cancellationToken)
        {
            var maximum = 0.0;
            var high = t1;
            var highY = y1;
            var stopped = Open;
            for (var grade = 0; grade < Grades; grade++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var low = .5 * high;
                var guess = new double[3];
                for (var i = 0; i < guess.Length; i++)
                    guess[i] = start[i] + (highY[i] - start[i]) * .5;
                if (solve(low, guess) is not { } lowY)
                    break;
                var bound = ReadSpanBound(curves, low, lowY, high, highY, tolerance, solve, endDomain, cancellationToken);
                if (bound.Kind != Within)
                {
                    stopped = bound.Kind;
                    break;
                }
                maximum = Math.Max(maximum, bound.Distance);
                high = low;
                highY = lowY;
            }
            var near = ReadNearBound(curves, start, high, highY, tolerance, filletAbout, endAbout, cancellationToken);
            if (near is { } accepted && accepted <= tolerance)
                return new(Within, Math.Max(maximum, accepted));
            return new(stopped == Over ? Over : high >= t1 ? Unenclosed : Open);
        }

        private double? ReadNearBound(NativeTangentRibCurves curves, double[] point, double time, double[] at,
            double tolerance, ReadNativeCuspRibAbout filletAbout, ReadNativeCuspRibAbout endAbout,
            CancellationToken cancellationToken)
        {
            if (!_fillet(point[0], Sigma(0), 0, out var origin) || !_end(point[1], point[2], 1, out var target) ||
                !TryRoot(time, at, out var held))
                return null;
            var normal = Mid(target.U).OffsetFrom(default).Cross(Mid(target.V).OffsetFrom(default));
            if (!normal.TryNormalizeDirection(out var n))
                return null;
            var frame = new NativeCuspRibFrame(Mid(origin.Position), n);
            double[] seed = [0, point[1], point[2]];
            var alpha0 = point[0];
            var offset = (held.Root[0] - alpha0).Magnitude;
            var ring = ReadFixedRing(curves, frame, alpha0, seed, time, 2 * offset, Widenings, tolerance,
                filletAbout, endAbout, cancellationToken);
            return ring.Kind switch
            {
                Within => ring.Distance,
                Over => ReadMovingBands(curves, frame, alpha0, seed, time, held.Root[0], tolerance,
                    filletAbout, endAbout, cancellationToken),
                _ => null,
            };
        }

        private NativeCuspRibBound ReadFixedRing(NativeTangentRibCurves curves, NativeCuspRibFrame frame, double alpha0,
            double[] seed, double hi, double half, int widenings, double tolerance,
            ReadNativeCuspRibAbout filletAbout, ReadNativeCuspRibAbout endAbout, CancellationToken cancellationToken)
        {
            var t = new RoundedInterval(0, hi);
            var sigma = Sigma(t);
            for (var i = 0; i < widenings; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var alpha = (RoundedInterval)alpha0 + new RoundedInterval(-half, half);
                if (!_fillet(alpha, sigma, 1, out var s) || !(half > 0 && double.IsFinite(half)))
                    return new(Open);
                if (Magnitude(s.U) * half > tolerance)
                    return new(Over);
                var band = new NativeCuspRibBand(t, t, 0, Sigma(0), alpha0, alpha0, null, alpha, half);
                if (ReadNearErrors(curves, band) is not { } bound || double.IsNaN(bound))
                    return new(Open);
                if (bound > tolerance)
                    return new(Over);
                if (KeepsSeparationSign(frame, sigma, Ring(half, 2 * half), Place, seed, filletAbout, endAbout, cancellationToken) &&
                    KeepsSeparationSign(frame, sigma, Ring(-2 * half, -half), Place, seed, filletAbout, endAbout, cancellationToken))
                    return new(Within, bound);
                half *= 2;
            }
            return new(Open);

            RoundedInterval Ring(double a, double b) => (RoundedInterval)alpha0 + new RoundedInterval(a, b);
            static (RoundedInterval Sigma, RoundedInterval Alpha, double Travel)? Place(RoundedInterval s, RoundedInterval a) =>
                (s, a, 0);
        }

        private double? ReadMovingBands(NativeTangentRibCurves curves, NativeCuspRibFrame frame, double alpha0,
            double[] seed, double hi, RoundedInterval root, double tolerance, ReadNativeCuspRibAbout filletAbout,
            ReadNativeCuspRibAbout endAbout, CancellationToken cancellationToken)
        {
            if (!ReadCenter(hi, out var hiCenter, out _))
                return null;
            var inside = (root - hiCenter).Magnitude;
            var maximum = 0.0;
            var half = 0.0;
            for (var i = 0; i < Grades; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var lo = .5 * hi;
                var t = new RoundedInterval(lo, hi);
                if (!ReadCenter(t, out var center, out var slope) || !ReadCenter(lo, out var loCenter, out _))
                    return null;
                var delta = loCenter - alpha0;
                var min = delta.Low > 0 ? delta.Low : delta.High < 0 ? -delta.High : 0;
                var h = (2.0 / 3) * min;
                if (!(h > 0 && double.IsFinite(2 * h)))
                    return null;
                half = Math.Max(h, .5 * half);
                if (double.IsNaN(inside) || inside > 2 * half)
                    return null;
                var band = new NativeCuspRibBand(t, t - hi, hi, Sigma(hi), hiCenter, center, slope,
                    center + new RoundedInterval(-half, half), half);
                if (ReadNearErrors(curves, band) is not { } bound || !(bound <= tolerance) ||
                    !KeepsSeparationSign(frame, t, new(half, 2 * half), Place, seed, filletAbout, endAbout, cancellationToken) ||
                    !KeepsSeparationSign(frame, t, new(-2 * half, -half), Place, seed, filletAbout, endAbout, cancellationToken))
                    return null;
                maximum = Math.Max(maximum, bound);
                var offset = ((RoundedInterval)delta.Magnitude + half).High;
                var fixedRing = ReadFixedRing(curves, frame, alpha0, seed, lo, offset, 1, tolerance,
                    filletAbout, endAbout, cancellationToken);
                if (fixedRing.Kind == Within)
                    return Math.Max(maximum, fixedRing.Distance);
                if (fixedRing.Kind == Open)
                    return null;
                (hi, hiCenter, inside) = (lo, loCenter, half);
            }
            return null;

            bool ReadCenter(RoundedInterval t, out RoundedInterval center, out RoundedInterval slope)
            {
                center = slope = default;
                if (!ReadNativeCuspRibCurveJet(curves.FilletUv, t, 1, out var jet))
                    return false;
                (center, slope) = (jet.Position.X, jet.First.X);
                return true;
            }

            (RoundedInterval Sigma, RoundedInterval Alpha, double Travel)? Place(RoundedInterval t, RoundedInterval a) =>
                ReadCenter(t, out var center, out _) ? (Sigma(t), center + a, center.High - center.Low) : null;
        }

        private bool KeepsSeparationSign(NativeCuspRibFrame frame, RoundedInterval x0, RoundedInterval b0,
            NativeCuspRibPlace place, double[] seed, ReadNativeCuspRibAbout filletAbout, ReadNativeCuspRibAbout endAbout,
            CancellationToken cancellationToken)
        {
            if (place(x0, b0) is not { } full || !_fillet(full.Alpha, full.Sigma, 1, out var jet))
                return false;
            var ls = Magnitude(jet.V);
            var la = Magnitude(jet.U);
            var boxes = new Stack<(RoundedInterval X, RoundedInterval B)>();
            boxes.Push((x0, b0));
            var seen = 0;
            while (boxes.TryPop(out var box))
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (++seen > RingBoxes || place(box.X, box.B) is not { } piece)
                    return false;
                var (s, a, travel) = piece;
                if (ReadSeparation(frame, s, a, seed, filletAbout, endAbout) is { } lambda &&
                    (lambda.Low > 0 || lambda.High < 0))
                    continue;
                var (x, b) = box;
                var xm = Mid(x);
                var bm = Mid(b);
                var moved = travel > 0 ? travel * la : 0;
                if ((s.High - s.Low) * ls + moved >= (b.High - b.Low) * la)
                {
                    if (!(x.Low < xm && xm < x.High))
                        return false;
                    boxes.Push((new(x.Low, xm), b));
                    boxes.Push((new(xm, x.High), b));
                }
                else
                {
                    if (!(b.Low < bm && bm < b.High))
                        return false;
                    boxes.Push((x, new(b.Low, bm)));
                    boxes.Push((x, new(bm, b.High)));
                }
            }
            return true;
        }

        private RoundedInterval? ReadSeparation(NativeCuspRibFrame frame, RoundedInterval sigma, RoundedInterval alpha,
            double[] start, ReadNativeCuspRibAbout filletAbout, ReadNativeCuspRibAbout endAbout)
        {
            var sm = Mid(sigma);
            var am = Mid(alpha);
            if (!filletAbout(am, sm, frame.Origin, out var at) || !_fillet(alpha, sigma, 1, out var s))
                return null;
            var n = new RoundedVector3d(frame.Normal);
            var f = Mid(at);
            var mid = (double[])start.Clone();
            if (!TrySettleSeparation(mid, out var inverse))
                return null;
            Span<RoundedInterval> root = stackalloc RoundedInterval[3];
            Span<RoundedInterval> region = stackalloc RoundedInterval[3];
            return TryEncloseNativeCuspRibRoot(mid, [1, 0, 0, 0, 1, 0, 0, 0, 1], Value, Derivative, root, region)
                ? root[0] : null;

            bool TrySettleSeparation(double[] y, out double[] inverseRows)
            {
                Span<RoundedInterval> rows = stackalloc RoundedInterval[9];
                Span<double> next = stackalloc double[3];
                var last = double.PositiveInfinity;
                inverseRows = [];
                for (var step = 0; step < 40; step++)
                {
                    if (!endAbout(y[1], y[2], frame.Origin, out var e) ||
                        !RawJacobian(y[1], y[2], rows) || !TryInverseOfRows(rows, out inverseRows))
                        return false;
                    var g = f.Along(frame.Normal, y[0]).OffsetFrom(Mid(e));
                    var size = 0.0;
                    for (var i = 0; i < 3; i++)
                    {
                        var d = inverseRows[3 * i] * g.X + inverseRows[3 * i + 1] * g.Y + inverseRows[3 * i + 2] * g.Z;
                        if (!double.IsFinite(d))
                            return false;
                        size = Math.Max(size, Math.Abs(d));
                        next[i] = y[i] - d;
                    }
                    if (size == 0 || size >= last)
                        return true;
                    next.CopyTo(y);
                    last = size;
                }
                return RawJacobian(y[1], y[2], rows) && TryInverseOfRows(rows, out inverseRows);
            }

            bool Value(ReadOnlySpan<RoundedInterval> _, Span<RoundedInterval> values)
            {
                if (!endAbout(mid[1], mid[2], frame.Origin, out var e))
                    return false;
                var g = (at - e) + n * mid[0];
                var ds = s.V;
                var da = s.U;
                for (var i = 0; i < values.Length; i++)
                    values[i] = Premultiply(i, g) + Premultiply(i, ds) * (sigma - sm) +
                        Premultiply(i, da) * (alpha - am);
                return true;
            }

            bool Derivative(ReadOnlySpan<RoundedInterval> y, Span<RoundedInterval> rows)
            {
                Span<RoundedInterval> original = stackalloc RoundedInterval[9];
                if (!RawJacobian(y[1], y[2], original))
                    return false;
                for (var j = 0; j < 3; j++)
                {
                    var column = new RoundedVector3d(original[j], original[j + 3], original[j + 6]);
                    for (var i = 0; i < 3; i++)
                        rows[3 * i + j] = Premultiply(i, column);
                }
                return true;
            }

            bool RawJacobian(RoundedInterval u, RoundedInterval v, Span<RoundedInterval> rows)
            {
                if (!_end(u, v, 1, out var e))
                    return false;
                Write(n, e.U * -1, e.V * -1, rows);
                return true;
            }

            RoundedInterval Premultiply(int row, RoundedVector3d a) =>
                inverse[3 * row] * a.X + inverse[3 * row + 1] * a.Y + inverse[3 * row + 2] * a.Z;

            static void Write(RoundedVector3d a, RoundedVector3d b, RoundedVector3d c, Span<RoundedInterval> rows)
            {
                (rows[0], rows[1], rows[2]) = (a.X, b.X, c.X);
                (rows[3], rows[4], rows[5]) = (a.Y, b.Y, c.Y);
                (rows[6], rows[7], rows[8]) = (a.Z, b.Z, c.Z);
            }
        }

        private double? ReadNearErrors(NativeTangentRibCurves curves, NativeCuspRibBand b)
        {
            var sigma = Sigma(b.T);
            if (!_fillet(b.Alpha, sigma, 1, out var s) || !_fillet(b.Center, sigma, 1, out var center) ||
                !_fillet(b.CenterAt, b.SigmaAt, 0, out var reference))
                return null;
            var offset = s.U * new RoundedInterval(-b.HalfWidth, b.HalfWidth);
            var known = center.V * _sigmaRate;
            if (b.Rate is { } c1)
                known += center.U * c1;
            var maximum = 0.0;
            if (!ReadImage(curves.Spatial, null) || !ReadImage(curves.FilletUv, _fillet) || !ReadImage(curves.EndUv, _end))
                return null;
            return maximum;

            bool ReadImage(BSplineCurve c, ReadNativeCuspRibJet? surface)
            {
                if (!ReadNativeCuspRibCurveJet(c, b.At, 0, out var at) ||
                    !ReadNativeCuspRibCurveJet(c, b.T, 1, out var on))
                    return false;
                var x0 = at.Position;
                var x1 = on.First;
                if (surface is not null)
                {
                    if (!surface(x0.X, x0.Y, 0, out var p) || !surface(on.Position.X, on.Position.Y, 1, out var q))
                        return false;
                    x0 = p.Position;
                    x1 = q.U * x1.X + q.V * x1.Y;
                }
                var d = Magnitude((x0 - reference.Position) + (x1 - known) * b.Dt + offset);
                if (!double.IsFinite(d))
                    return false;
                maximum = Math.Max(maximum, d);
                return true;
            }
        }

        private static double Mid(RoundedInterval i) => .5 * (i.Low + i.High);

        private static Point3d Mid(RoundedVector3d p) => new(Mid(p.X), Mid(p.Y), Mid(p.Z));
    }
}
