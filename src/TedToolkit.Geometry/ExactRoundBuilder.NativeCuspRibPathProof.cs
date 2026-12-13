// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend/fillet_geom/tangent_end_rib/certificate.rs::{root_at,path_over},
// scoped to the ordinary rib with no standoff and linear section progression.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private delegate bool ReadNativeCuspRibJet(RoundedInterval u, RoundedInterval v, int order,
        out SurfaceCertification.GapSurfaceJet jet);

    private readonly record struct NativeCuspRibProofPoint(double T, double[] Guess, RoundedInterval[] Root);

    private readonly record struct NativeCuspRibQuadratic(double Value, double Rate, double HalfSecondRate)
    {
        internal RoundedInterval At(RoundedInterval dt) =>
            (RoundedInterval)Value + Rate * dt + HalfSecondRate * (dt * dt);

        internal RoundedInterval Derivative(RoundedInterval dt) => (RoundedInterval)Rate + 2 * HalfSecondRate * dt;
    }

    private sealed record NativeCuspRibRootPath(double Middle, NativeCuspRibQuadratic[] Coefficients,
        RoundedInterval[] Region, RoundedInterval[] Hull)
    {
        internal bool Holds(NativeCuspRibProofPoint p)
        {
            var dt = (RoundedInterval)p.T - Middle;
            for (var i = 0; i < Coefficients.Length; i++)
            {
                var c = Coefficients[i].At(dt);
                var lo = ((RoundedInterval)c.High + Region[i].Low).High;
                var hi = ((RoundedInterval)c.Low + Region[i].High).Low;
                if (!(lo <= p.Root[i].Low && p.Root[i].High <= hi))
                    return false;
            }
            return true;
        }
    }

    private sealed partial class NativeCuspRibSystem(double sigma0, double sigmaRate,
        ReadNativeCuspRibJet fillet, ReadNativeCuspRibJet end, ReadNativeCuspRibAbout filletAbout,
        ReadNativeCuspRibAbout endAbout)
    {
        private readonly double _sigmaRate = sigmaRate;
        private readonly ReadNativeCuspRibJet _fillet = fillet;
        private readonly ReadNativeCuspRibJet _end = end;
        // Here the rib's across-section coordinate is V. The unknowns are
        // U on the fillet and the two UV coordinates on its end face.
        internal bool TryRoot(double t, double[] guess, out NativeCuspRibProofPoint point)
        {
            point = default;
            var root = new RoundedInterval[3];
            Span<RoundedInterval> region = stackalloc RoundedInterval[3];
            if (!TryInverse(t, guess, out var inverse) ||
                !TryEncloseNativeCuspRibRoot(guess, inverse, Value, Jacobian, root, region))
                return false;
            point = new(t, guess, root);
            return true;

            bool Value(ReadOnlySpan<RoundedInterval> y, Span<RoundedInterval> output) => ReadValue(t, y, output);
            bool Jacobian(ReadOnlySpan<RoundedInterval> y, Span<RoundedInterval> output) => ReadJacobian(t, y, output);
        }

        internal NativeCuspRibRootPath? ReadPath(NativeCuspRibProofPoint a, NativeCuspRibProofPoint b, double[] middle)
        {
            var tm = .5 * (a.T + b.T);
            var h = .5 * (b.T - a.T);
            var t = new RoundedInterval(a.T, b.T);
            var dt = t - tm;
            var coefficients = new NativeCuspRibQuadratic[3];
            var center = new RoundedInterval[3];
            var rate = new RoundedInterval[3];
            for (var i = 0; i < coefficients.Length; i++)
            {
                var alpha = middle[i];
                var beta = (b.Guess[i] - a.Guess[i]) / (2 * h);
                var gamma = (b.Guess[i] - 2 * alpha + a.Guess[i]) / (2 * h * h);
                if (!double.IsFinite(beta) || !double.IsFinite(gamma))
                    return null;
                var q = coefficients[i] = new(alpha, beta, gamma);
                center[i] = q.At(dt);
                rate[i] = q.Derivative(dt);
            }

            var root = new RoundedInterval[3];
            var region = new RoundedInterval[3];
            if (!TryInverse(tm, middle, out var inverse) ||
                !TryEncloseNativeCuspRibRoot([0, 0, 0], inverse, Value, Jacobian, root, region))
                return null;
            var path = new NativeCuspRibRootPath(tm, coefficients, region,
                [center[0] + root[0], center[1] + root[1], center[2] + root[2]]);
            return path.Holds(a) && path.Holds(b) ? path : null;

            bool Value(ReadOnlySpan<RoundedInterval> _, Span<RoundedInterval> output)
            {
                if (!ReadValue(tm, [(RoundedInterval)middle[0], middle[1], middle[2]], output) ||
                    !_fillet(center[0], Sigma(t), 1, out var s) ||
                    !_end(center[1], center[2], 1, out var e))
                    return false;
                var slope = s.V * _sigmaRate + s.U * rate[0] - (e.U * rate[1] + e.V * rate[2]);
                Write(new RoundedVector3d(output[0], output[1], output[2]) + slope * dt, output);
                return true;
            }

            bool Jacobian(ReadOnlySpan<RoundedInterval> shift, Span<RoundedInterval> output) =>
                ReadJacobian(t, [center[0] + shift[0], center[1] + shift[1], center[2] + shift[2]], output);
        }

        private bool TryInverse(double t, double[] y, out double[] inverse)
        {
            inverse = [];
            Span<RoundedInterval> matrix = stackalloc RoundedInterval[9];
            if (!ReadJacobian(t, [(RoundedInterval)y[0], y[1], y[2]], matrix))
                return false;
            return TryInverseOfRows(matrix, out inverse);
        }

        private static bool TryInverseOfRows(ReadOnlySpan<RoundedInterval> matrix, out double[] inverse)
        {
            inverse = [];
            var a = new Vector3d(Mid(matrix[0]), Mid(matrix[3]), Mid(matrix[6]));
            var b = new Vector3d(Mid(matrix[1]), Mid(matrix[4]), Mid(matrix[7]));
            var c = new Vector3d(Mid(matrix[2]), Mid(matrix[5]), Mid(matrix[8]));
            var x = b.Cross(c);
            var z = a.Cross(b);
            var w = a.Dot(x);
            if (w == 0 || !double.IsFinite(w))
                return false;
            var v = c.Cross(a);
            inverse = [x.X / w, x.Y / w, x.Z / w, v.X / w, v.Y / w, v.Z / w, z.X / w, z.Y / w, z.Z / w];
            return true;

            static double Mid(RoundedInterval i) => .5 * (i.Low + i.High);
        }

        private bool ReadValue(RoundedInterval t, ReadOnlySpan<RoundedInterval> y, Span<RoundedInterval> output)
        {
            if (!_end(Mid(y[1]), Mid(y[2]), 0, out var nearEnd))
                return false;
            var origin = Mid(nearEnd.Position);
            if (!filletAbout(y[0], Sigma(t), origin, out var s) || !endAbout(y[1], y[2], origin, out var e))
                return false;
            Write(s - e, output);
            return true;
        }

        private bool ReadJacobian(RoundedInterval t, ReadOnlySpan<RoundedInterval> y, Span<RoundedInterval> output)
        {
            if (!_fillet(y[0], Sigma(t), 1, out var s) || !_end(y[1], y[2], 1, out var e))
                return false;
            var u = e.U * -1;
            var v = e.V * -1;
            output[0] = s.U.X;
            output[1] = u.X;
            output[2] = v.X;
            output[3] = s.U.Y;
            output[4] = u.Y;
            output[5] = v.Y;
            output[6] = s.U.Z;
            output[7] = u.Z;
            output[8] = v.Z;
            return true;
        }

        private RoundedInterval Sigma(RoundedInterval t)
        {
            var value = (RoundedInterval)sigma0 + _sigmaRate * t;
            if (t.Low < 0 || t.High > 1)
                return value;
            var end = (RoundedInterval)sigma0 + _sigmaRate;
            var bounded = new RoundedInterval(Math.Max(value.Low, Math.Min(sigma0, end.Low)),
                Math.Min(value.High, Math.Max(sigma0, end.High)));
            return bounded.Low <= bounded.High ? bounded : RoundedInterval.Whole;
        }

        private static void Write(RoundedVector3d value, Span<RoundedInterval> output)
        {
            output[0] = value.X;
            output[1] = value.Y;
            output[2] = value.Z;
        }
    }
}
