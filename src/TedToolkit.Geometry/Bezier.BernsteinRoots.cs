// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Descartes isolation and the rounding-band treatment in ssi/src/field.rs.

namespace TedToolkit.Geometry;

public static partial class Bezier
{
    /// <summary>Isolates roots of a univariate Bernstein polynomial on the unit interval.</summary>
    /// <param name="coefficients">The finite coefficients in increasing Bernstein index order.</param>
    /// <param name="zeroTolerance">The finite nonnegative coefficient magnitude treated as zero.</param>
    /// <param name="roots">Increasing root parameters on success. A contiguous near-zero band contributes its midpoint.</param>
    /// <returns>True for a completed isolated-root search. An everywhere near-zero polynomial or an exhausted search returns false.</returns>
    /// <exception cref="ArgumentException">The coefficients are empty or nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The zero tolerance is invalid.</exception>
    public static bool TryFindBernsteinRoots(ReadOnlySpan<double> coefficients, double zeroTolerance, out double[] roots)
    {
        if (!(zeroTolerance >= 0 && double.IsFinite(zeroTolerance)))
            throw new ArgumentOutOfRangeException(nameof(zeroTolerance));
        var magnitude = 0d;
        foreach (var value in coefficients)
        {
            if (!double.IsFinite(value))
                throw new ArgumentException("Bernstein coefficients must be finite.", nameof(coefficients));
            magnitude = Math.Max(magnitude, Math.Abs(value));
        }
        if (coefficients.IsEmpty)
            throw new ArgumentException("Provide at least one Bernstein coefficient.", nameof(coefficients));
        roots = [];
        if (magnitude <= zeroTolerance)
            return false;

        var normalized = coefficients.ToArray();
        for (var i = 0; i < normalized.Length; i++)
            normalized[i] /= magnitude;
        var clear = zeroTolerance / magnitude;
        var result = new List<double>();
        var flat = new List<ParameterInterval>();
        var work = new Stack<(double[] Coefficients, double Min, double Max, int Depth)>();
        work.Push((normalized, 0, 1, 0));
        Span<double> scratch = coefficients.Length <= 128 ? stackalloc double[coefficients.Length] : new double[coefficients.Length];
        var budget = 20_000;
        while (work.TryPop(out var item))
        {
            if (--budget < 0)
                return false;
            var b = item.Coefficients;
            var min = b[0];
            var max = min;
            var changes = 0;
            for (var i = 1; i < b.Length; i++)
            {
                min = Math.Min(min, b[i]);
                max = Math.Max(max, b[i]);
                if ((b[i] > 0) != (b[i - 1] > 0))
                    changes++;
            }
            if (min > clear || max < -clear)
                continue;
            if ((min >= -clear && max <= clear) || item.Depth > 52)
            {
                flat.Add(new(item.Min, item.Max));
                continue;
            }
            if (changes == 1 && (b[0] > 0) != (b[^1] > 0))
            {
                var lo = 0d;
                var hi = 1d;
                for (var step = 0; step < 80; step++)
                {
                    var x = .5 * (lo + hi);
                    if (x == lo || x == hi)
                        break;
                    if ((EvaluateBernstein(b, x, scratch) > 0) == (b[0] > 0))
                        lo = x;
                    else
                        hi = x;
                }
                result.Add(double.Lerp(item.Min, item.Max, .5 * (lo + hi)));
                continue;
            }
            var center = .5 * (item.Min + item.Max);
            var (left, right) = BisectBernsteinInPlace(b);
            work.Push((right, center, item.Max, item.Depth + 1));
            work.Push((left, item.Min, center, item.Depth + 1));
        }

        if (flat.Count > 0)
        {
            // The depth-first traversal has already ordered the disjoint bands.
            var band = flat[0];
            for (var i = 1; i < flat.Count; i++)
            {
                var next = flat[i];
                if (next.Min <= band.Max + 1e-12)
                    band = new(band.Min, next.Max);
                else
                {
                    result.Add(band.Midpoint);
                    band = next;
                }
            }
            result.Add(band.Midpoint);
        }
        result.Sort();
        var unique = new List<double>(result.Count);
        foreach (var root in result)
            if (unique.Count == 0 || root - unique[^1] > 1e-14)
                unique.Add(root);
        roots = unique.ToArray();
        return true;
    }

    internal static double EvaluateBernstein(ReadOnlySpan<double> coefficients, double parameter, Span<double> scratch)
    {
        coefficients.CopyTo(scratch);
        return BernsteinSurfacePolynomial.EvaluateLine(scratch[..coefficients.Length], parameter);
    }

    internal static (double[] Lower, double[] Upper) BisectBernsteinInPlace(Span<double> work)
    {
        var length = work.Length;
        var left = new double[length];
        var right = new double[length];
        for (var count = length; count > 0; count--)
        {
            left[length - count] = work[0];
            right[count - 1] = work[count - 1];
            for (var i = 1; i < count; i++)
                work[i - 1] = .5 * (work[i - 1] + work[i]);
        }
        return (left, right);
    }
}
