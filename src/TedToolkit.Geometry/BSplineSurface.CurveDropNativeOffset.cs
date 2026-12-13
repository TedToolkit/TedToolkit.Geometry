// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Ports nurbs/srf_nurb.rs and surface/offset_surface.rs::plain_or_simple for the temporary STEP provider.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private sealed partial class CurveDropTrace
    {
        private bool _useNativeStepOffsetEvaluation;

        private bool TryReadNativeStepOffsetTangents(Point2d uv, double offset, SplineKnotSide sideU,
            SplineKnotSide sideV, bool onKnotLine, out Vector3d u, out Vector3d v)
        {
            // DropOffset uses the offset's default sides except on a settled C0 line or at zero offset.
            if (!onKnotLine && offset != 0)
                sideU = sideV = SplineKnotSide.Right;
            var jet = surface.ReadNativeStepProviderSecondJet(uv, sideU, sideV);
            u = jet.DerivativeU;
            v = jet.DerivativeV;
            if (offset == 0)
                return u.IsFinite && v.IsFinite;

            var cross = u.Cross(v);
            var length = Math.Sqrt(cross.LengthSquared);
            if (!(length >= SurfaceEffectiveZero && double.IsFinite(length)))
                return false;
            var normal = cross.Divide(length);
            var crossU = jet.DerivativeUU.Cross(v).Add(u.Cross(jet.DerivativeUV));
            var crossV = jet.DerivativeUV.Cross(v).Add(u.Cross(jet.DerivativeVV));
            var normalU = crossU.Subtract(normal.Scale(normal.Dot(crossU))).Divide(length);
            var normalV = crossV.Subtract(normal.Scale(normal.Dot(crossV))).Divide(length);
            u = u.Add(normalU.Scale(offset));
            v = v.Add(normalV.Scale(offset));
            return u.IsFinite && v.IsFinite;
        }
    }

    // N_SrfDerivs forms rational basis derivatives first, then sums absolute Cartesian controls.
    // A unit-weight provider net takes this same path. Centering the controls changes rounding
    // in the second derivatives on a short terminal span and changes the fitted offset tangent.
    private SurfaceDerivatives3d ReadNativeStepProviderSecondJet(Point2d uv, SplineKnotSide sideU, SplineKnotSide sideV,
        bool? authoredHasNonUnitWeights = null)
    {
        var widthU = DegreeU + 1;
        var widthV = DegreeV + 1;
        Span<double> du = stackalloc double[3 * widthU];
        Span<double> dv = stackalloc double[3 * widthV];
        var firstU = ReadNativeStepBasis(_knotsU, DegreeU, uv.X, sideU, du);
        var firstV = ReadNativeStepBasis(_knotsV, DegreeV, uv.Y, sideV, dv);
        Span<double> denominator = stackalloc double[9];
        var hasWeights = authoredHasNonUnitWeights ?? _weights.Length != 0;
        if (hasWeights)
        {
            Span<double> row = stackalloc double[widthU];
            for (var l = 0; l <= 2; l++)
            {
                for (var i = 0; i < widthU; i++)
                {
                    row[i] = 0;
                    var offset = (firstU + i) * _countV + firstV;
                    for (var j = 0; j < widthV; j++)
                        row[i] += _weights[offset + j] * dv[l * widthV + j];
                }
                for (var k = 0; k <= 2; k++)
                {
                    var value = 0d;
                    for (var i = 0; i < widthU; i++)
                        value += row[i] * du[k * widthU + i];
                    denominator[k * 3 + l] = value;
                }
            }
        }
        var inverseWeight = hasWeights ? 1 / denominator[0] : 1;
        if (!double.IsFinite(inverseWeight))
            throw new ArithmeticException("The temporary STEP surface has no finite homogeneous derivative.");

        Span<Vector3d> partials = stackalloc Vector3d[9];
        partials.Clear();
        Span<double> own = stackalloc double[9];
        for (var n = 0; n < widthU; n++)
        for (var m = 0; m < widthV; m++)
        {
            var index = (firstU + n) * _countV + firstV + m;
            var p = _controlPoints[index];
            var control = new Vector3d(p.X, p.Y, p.Z);
            var weight = hasWeights ? _weights[index] : 1;
            if (hasWeights)
                control = control.Scale(weight).Scale(1 / weight);
            for (var k = 0; k <= 2; k++)
            for (var l = 0; l <= 2 - k; l++)
            {
                var slot = k * 3 + l;
                var value = weight * du[k * widthU + n] * dv[l * widthV + m];
                if (hasWeights)
                {
                    for (var j = 1; j <= l; j++)
                        value -= NativeSecondBinomial(l, j) * denominator[j] * own[k * 3 + l - j];
                    for (var i = 1; i <= k; i++)
                    {
                        var choose = NativeSecondBinomial(k, i);
                        value -= choose * denominator[i * 3] * own[(k - i) * 3 + l];
                        var mixed = 0d;
                        for (var j = 1; j <= l; j++)
                            mixed += NativeSecondBinomial(l, j) * denominator[i * 3 + j] * own[(k - i) * 3 + l - j];
                        value -= choose * mixed;
                    }
                    value *= inverseWeight;
                }
                own[slot] = value;
                partials[slot] = partials[slot].Add(control.Scale(value));
            }
        }

        return new(partials[0].AsPoint(), partials[3], partials[1], partials[6], partials[4], partials[2]);

        static double NativeSecondBinomial(int n, int i) => n == 2 && i == 1 ? 2 : 1;
    }

    // N_SrfBasisDerivs uses the surface form of A2.3. Keep its denominator sum and
    // its division before multiplication, including the order of the second derivative row.
    private static int ReadNativeStepBasis(ReadOnlySpan<double> knots, int degree, double parameter,
        SplineKnotSide side, Span<double> derivatives)
    {
        var width = degree + 1;
        var last = knots.Length - width - 1;
        var span = SplineBasis.FindSpan(knots, degree, parameter, side);
        if (parameter >= knots[last + 1])
            while (span > degree && knots[span + 1] < knots[span] + SurfaceEffectiveZero)
                span--;
        if (parameter <= knots[degree])
            while (span < last && knots[span + 1] < knots[span] + SurfaceEffectiveZero)
                span++;

        Span<double> left = stackalloc double[width];
        Span<double> right = stackalloc double[width];
        Span<double> ndu = stackalloc double[width * width];
        ndu[0] = 1;
        for (var j = 1; j <= degree; j++)
        {
            left[j] = parameter - knots[span + 1 - j];
            right[j] = knots[span + j] - parameter;
            var saved = 0d;
            for (var r = 0; r < j; r++)
            {
                var rightPart = right[r + 1];
                var leftPart = left[j - r];
                var sum = rightPart + leftPart;
                ndu[j * width + r] = sum;
                var term = ndu[r * width + j - 1] / sum;
                ndu[r * width + j] = saved + rightPart * term;
                saved = leftPart * term;
            }
            ndu[j * width + j] = saved;
        }
        derivatives.Clear();
        for (var j = 0; j <= degree; j++)
            derivatives[j] = ndu[j * width + degree];

        Span<double> work = stackalloc double[2 * width];
        var order = Math.Min(2, degree);
        for (var r = 0; r <= degree; r++)
        {
            var prior = 0;
            var next = width;
            work[prior] = 1;
            for (var k = 1; k <= order; k++)
            {
                var value = 0d;
                var rk = r - k;
                var pk = degree - k;
                var denominator = (pk + 1) * width;
                if (r >= k)
                {
                    var term = work[prior] / ndu[denominator + rk];
                    work[next] = term;
                    value = term * ndu[rk * width + pk];
                }
                var first = rk >= -1 ? 1 : -rk;
                var lastTerm = r - 1 <= pk ? k - 1 : degree - r;
                for (var j = first; j <= lastTerm; j++)
                {
                    var term = (work[prior + j] - work[prior + j - 1]) / ndu[denominator + rk + j];
                    work[next + j] = term;
                    value += term * ndu[(rk + j) * width + pk];
                }
                if (r <= pk)
                {
                    var term = -work[prior + k - 1] / ndu[denominator + r];
                    work[next + k] = term;
                    value += term * ndu[r * width + pk];
                }
                derivatives[k * width + r] = value;
                (prior, next) = (next, prior);
            }
        }
        var factor = degree;
        for (var k = 1; k <= order; k++)
        {
            for (var j = 0; j <= degree; j++)
                derivatives[k * width + j] *= factor;
            factor *= degree - k;
        }
        return span - degree;
    }
}
