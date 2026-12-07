// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts tensor Bernstein operations in SolidCore's blend/blend_setback/certify.rs.

namespace TedToolkit.Geometry;

internal enum BernsteinSign
{
    Undetermined = -1,
    NegativeWitness = 0,
    Nonnegative = 1,
}

// Coefficients are stored with V varying fastest. The constructor takes ownership of the array.
internal sealed class BernsteinTensor
{
    private readonly double[] _controls;

    internal BernsteinTensor(int degreeU, int degreeV, double[] controls)
    {
        if (degreeU < 0 || degreeV < 0 || controls.Length != (degreeU + 1L) * (degreeV + 1L))
            throw new ArgumentException("The Bernstein coefficients must match the two degrees.", nameof(controls));
        DegreeU = degreeU;
        DegreeV = degreeV;
        _controls = controls;
    }

    internal int DegreeU { get; }
    internal int DegreeV { get; }
    internal ReadOnlySpan<double> Controls => _controls;
    internal double this[int u, int v] => _controls[u * (DegreeV + 1) + v];
    internal static BernsteinTensor Constant(double value) => new(0, 0, [value]);

    internal BernsteinTensor AddScaled(double scale, BernsteinTensor other)
    {
        var u = Math.Max(DegreeU, other.DegreeU);
        var v = Math.Max(DegreeV, other.DegreeV);
        var result = CopyElevated(u, v);
        var right = other.DegreeU == u && other.DegreeV == v ? other._controls : other.CopyElevated(u, v);
        for (var i = 0; i < result.Length; i++)
            result[i] += scale * right[i];
        return new(u, v, result);
    }

    internal double[] CopyElevated(int u, int v)
    {
        if (u < DegreeU || v < DegreeV)
            throw new ArgumentException("The target degrees must contain the polynomial's current degrees.");
        if (u == DegreeU && v == DegreeV)
            return (double[])_controls.Clone();
        var width = DegreeV + 1;
        var alongU = _controls;
        if (u != DegreeU)
        {
            alongU = new double[checked((u + 1) * width)];
            var column = new double[DegreeU + 1];
            for (var j = 0; j < width; j++)
            {
                for (var i = 0; i < column.Length; i++)
                    column[i] = this[i, j];
                var raised = BernsteinPolynomial.Elevate(column, u);
                for (var i = 0; i <= u; i++)
                    alongU[i * width + j] = raised[i];
            }
        }
        if (v == DegreeV)
            return alongU;
        var result = new double[checked((u + 1) * (v + 1))];
        for (var i = 0; i <= u; i++)
            BernsteinPolynomial.Elevate(alongU.AsSpan(i * width, width), v).CopyTo(result, i * (v + 1));
        return result;
    }

    internal BernsteinTensor Differentiate(SurfaceParameterAxis axis)
    {
        var alongU = axis == SurfaceParameterAxis.U;
        var degree = alongU ? DegreeU : DegreeV;
        var u = alongU ? Math.Max(0, DegreeU - 1) : DegreeU;
        var v = alongU ? DegreeV : Math.Max(0, DegreeV - 1);
        var result = new double[checked((u + 1) * (v + 1))];
        if (degree > 0)
        {
            var du = alongU ? 1 : 0;
            var dv = alongU ? 0 : 1;
            for (var i = 0; i <= u; i++)
            for (var j = 0; j <= v; j++)
                result[i * (v + 1) + j] = degree * (this[i + du, j + dv] - this[i, j]);
        }
        return new(u, v, result);
    }

    internal (BernsteinTensor Lower, BernsteinTensor Upper) Split(SurfaceParameterAxis axis)
    {
        var lower = new double[_controls.Length];
        var upper = new double[_controls.Length];
        var alongU = axis == SurfaceParameterAxis.U;
        var (degree, other) = alongU ? (DegreeU, DegreeV) : (DegreeV, DegreeU);
        var (stride, next) = alongU ? (DegreeV + 1, 1) : (1, DegreeV + 1);
        var work = new double[degree + 1];
        for (var k = 0; k <= other; k++)
        {
            var start = k * next;
            for (var i = 0; i <= degree; i++)
                work[i] = _controls[start + i * stride];
            for (var remaining = degree; remaining >= 0; remaining--)
            {
                lower[start + (degree - remaining) * stride] = work[0];
                upper[start + remaining * stride] = work[remaining];
                for (var i = 0; i < remaining; i++)
                    work[i] = .5 * (work[i] + work[i + 1]);
            }
        }
        return (new(DegreeU, DegreeV, lower), new(DegreeU, DegreeV, upper));
    }

    internal BernsteinTensor[] SplitFour()
    {
        var (left, right) = Split(SurfaceParameterAxis.U);
        var (lowerLeft, upperLeft) = left.Split(SurfaceParameterAxis.V);
        var (lowerRight, upperRight) = right.Split(SurfaceParameterAxis.V);
        return [lowerLeft, upperLeft, lowerRight, upperRight];
    }

    internal BernsteinTensor[] Subdivide(int levels)
    {
        BernsteinTensor[] pieces = [this];
        for (var level = 0; level < levels; level++)
        {
            var next = new BernsteinTensor[checked(4 * pieces.Length)];
            for (var i = 0; i < pieces.Length; i++)
                pieces[i].SplitFour().CopyTo(next, 4 * i);
            pieces = next;
        }
        return pieces;
    }

    internal BernsteinSign CheckNonnegative(double tolerance, int depth)
    {
        if (this[0, 0] < -tolerance || this[0, DegreeV] < -tolerance ||
            this[DegreeU, 0] < -tolerance || this[DegreeU, DegreeV] < -tolerance)
            return BernsteinSign.NegativeWitness;
        var least = double.PositiveInfinity;
        foreach (var value in _controls)
        {
            if (!double.IsFinite(value))
                return BernsteinSign.Undetermined;
            least = Math.Min(least, value);
        }
        if (least >= -tolerance)
            return BernsteinSign.Nonnegative;
        if (depth <= 0)
            return BernsteinSign.Undetermined;

        var result = BernsteinSign.Nonnegative;
        foreach (var piece in SplitFour())
        {
            var sign = piece.CheckNonnegative(tolerance, depth - 1);
            if (sign == BernsteinSign.NegativeWitness)
                return sign;
            if (sign == BernsteinSign.Undetermined)
                result = sign;
        }
        return result;
    }

    internal double MaximumMagnitude()
    {
        var scale = 0d;
        foreach (var value in _controls)
            scale = Math.Max(scale, Math.Abs(value));
        return scale;
    }

    internal BernsteinTensor Scale(double scale)
    {
        var result = new double[_controls.Length];
        for (var i = 0; i < result.Length; i++)
            result[i] = scale * _controls[i];
        return new(DegreeU, DegreeV, result);
    }

    internal BernsteinTensor ClearVSides(bool start, bool end)
    {
        if (!start && !end)
            return this;
        var result = (double[])_controls.Clone();
        for (var i = 0; i <= DegreeU; i++)
        {
            if (start)
                result[i * (DegreeV + 1)] = 0;
            if (end)
                result[i * (DegreeV + 1) + DegreeV] = 0;
        }
        return new(DegreeU, DegreeV, result);
    }

    internal readonly record struct Scaled(int DegreeU, int DegreeV, double[] Controls);

    // Cache one running-product binomial row per degree, preserving the
    // summation and multiplication order of the pinned certificate.
    internal sealed class Products
    {
        private readonly List<double[]> _binomials = [];

        internal BernsteinTensor Multiply(BernsteinTensor a, BernsteinTensor b) => Multiply(Scale(a), Scale(b));

        internal Scaled Scale(BernsteinTensor tensor)
        {
            var u = GetBinomials(tensor.DegreeU);
            var v = GetBinomials(tensor.DegreeV);
            var result = new double[tensor._controls.Length];
            for (var i = 0; i < u.Length; i++)
            for (var j = 0; j < v.Length; j++)
                result[i * v.Length + j] = tensor[i, j] * u[i] * v[j];
            return new(tensor.DegreeU, tensor.DegreeV, result);
        }

        internal BernsteinTensor Multiply(Scaled a, Scaled b)
        {
            var u = checked(a.DegreeU + b.DegreeU);
            var v = checked(a.DegreeV + b.DegreeV);
            var width = v + 1;
            var result = new double[checked((u + 1) * width)];
            for (var i = 0; i <= a.DegreeU; i++)
            for (var j = 0; j <= a.DegreeV; j++)
            {
                var value = a.Controls[i * (a.DegreeV + 1) + j];
                if (value == 0)
                    continue;
                for (var k = 0; k <= b.DegreeU; k++)
                {
                    var start = (i + k) * width + j;
                    var other = k * (b.DegreeV + 1);
                    for (var l = 0; l <= b.DegreeV; l++)
                        result[start + l] += value * b.Controls[other + l];
                }
            }
            var ub = GetBinomials(u);
            var vb = GetBinomials(v);
            for (var i = 0; i <= u; i++)
            for (var j = 0; j <= v; j++)
                result[i * width + j] /= ub[i] * vb[j];
            return new(u, v, result);
        }

        private double[] GetBinomials(int degree)
        {
            while (_binomials.Count <= degree)
            {
                var n = _binomials.Count;
                var row = new double[n + 1];
                for (var k = 0; k <= n; k++)
                {
                    var value = 1d;
                    for (var i = 1; i <= k; i++)
                        value = value * (n + i - k) / i;
                    row[k] = value;
                }
                _binomials.Add(row);
            }
            return _binomials[degree];
        }
    }
}
