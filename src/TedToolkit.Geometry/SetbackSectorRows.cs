// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SectorRows and sector_conditions in SolidCore's blend/blend_setback/convexity.rs.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

internal sealed class SetbackSectorRows : SetbackConstraintSource
{
    private const double CoefficientThreshold = 1e-11;
    private const double RelativeScanBound = 1e-10;
    private const double MinimumNormal = 2.2250738585072014e-308;
    private const double MaximumScanMagnitude = double.MaxValue / 16;

    // SectorPatch::free_runs stores the three affine rows for a coefficient
    // consecutively. The full direction-by-variable matrix is never stored.
    private sealed record PatchRange(int Start, int Count, int CoefficientsPerPiece, BernsteinTensor[][] Fixed,
        double Scale, double Orientation, double InsideMargin, double[][] Weights, double[] Runs)
    {
        internal bool BoundedWeights { get; } = Weights.All(row => row.All(w => Math.Abs(w) <= 2));
        internal double Turn { get; } = Weights.Min(row => row[0] + row[2]);
        internal Seen[] History { get; } = new Seen[Fixed[0].Length * CoefficientsPerPiece];
    }

    // The norms and scale are independent of the iterate. A positive scan ID
    // also records a bound for every direction, including currently selected rows.
    private struct Seen
    {
        internal int Scan;
        internal double Margin;
        internal double Peak;
        internal double Reach;
        internal double Scale;
        internal bool Regular;
        internal bool Measured;
    }

    // Drift is local to this QP. The solution is mutated in place between blocks, so
    // keep a snapshot and measure each referenced displacement at most once.
    private sealed class Drift
    {
        private readonly List<double[]> _solutions = [];
        private readonly List<double> _distances = [];

        internal int Begin(ReadOnlySpan<double> solution)
        {
            if (_solutions.Count == 0 || !MemoryMarshal.AsBytes(solution).SequenceEqual(MemoryMarshal.AsBytes(_solutions[^1].AsSpan())))
            {
                _solutions.Add(solution.ToArray());
                _distances.Add(double.NaN);
                CollectionsMarshal.AsSpan(_distances).Fill(double.NaN);
            }
            return _solutions.Count;
        }

        internal double Since(int scan)
        {
            var distance = _distances[scan - 1];
            if (!double.IsNaN(distance))
                return distance;
            var earlier = _solutions[scan - 1];
            var current = _solutions[^1];
            distance = 0;
            for (var f = 0; f < current.Length; f++)
            {
                var difference = Math.Abs(current[f] - earlier[f]);
                distance = double.IsFinite(difference) ? Math.Max(distance, difference) : double.PositiveInfinity;
            }
            _distances[scan - 1] = distance;
            return distance;
        }
    }

    private readonly int _free;
    private readonly PatchRange[] _patches;
    private readonly Drift _drift = new();
    private long _materializations;

    private SetbackSectorRows(int free, PatchRange[] patches, int count) : base(count)
    {
        _free = free;
        _patches = patches;
    }

    internal override long Materializations => _materializations;

    internal static SetbackSectorRows Create(int free, ReadOnlySpan<SetbackSectorPatch> patches)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(free);
        var freeComponents = checked(3 * free);
        var ranges = new PatchRange[patches.Length];
        var start = 0;
        for (var i = 0; i < ranges.Length; i++)
        {
            var patch = patches[i];
            var pieces = patch.Pieces;
            if (pieces.Fixed.Length != 3 || pieces.Free.Length != freeComponents || pieces.Angles.Length < 2)
                throw new ArgumentException("The sector pieces must match the free variables and direction fan.", nameof(patches));
            var pieceCount = pieces.Fixed[0].Length;
            var coefficients = pieceCount == 0 ? 0 : pieces.Fixed[0][0].Controls.Length;
            foreach (var component in pieces.Fixed.Concat(pieces.Free))
            {
                if (component.Length != pieceCount || component.Any(piece => piece.Controls.Length != coefficients))
                    throw new ArgumentException("Every curvature component must use the same sector piece dimensions.", nameof(patches));
            }
            var angles = pieces.Angles;
            var weights = new double[checked(2 * (angles.Length - 1))][];
            for (var angle = 0; angle < angles.Length - 1; angle++)
            {
                var c0 = Math.Cos(angles[angle]);
                var s0 = Math.Sin(angles[angle]);
                var c1 = Math.Cos(angles[angle + 1]);
                var s1 = Math.Sin(angles[angle + 1]);
                weights[2 * angle] = [c0 * c0, c0 * s0 + s0 * c0, s0 * s0];
                weights[2 * angle + 1] = [c0 * c1, c0 * s1 + s0 * c1, s0 * s1];
            }
            var count = checked(pieceCount * coefficients * weights.Length);
            var runs = new double[checked(pieceCount * coefficients * freeComponents)];
            for (var piece = 0; piece < pieceCount; piece++)
            for (var index = 0; index < coefficients; index++)
            {
                var offset = (piece * coefficients + index) * freeComponents;
                for (var component = 0; component < freeComponents; component++)
                    runs[offset + component] = pieces.Free[component][piece].Controls[index];
            }
            ranges[i] = new(start, count, coefficients, pieces.Fixed, pieces.Scale, patch.Orientation,
                patch.InsideMargin, weights, runs);
            start = checked(start + count);
        }
        return new(free, ranges, start);
    }

    internal override bool TryRead(int slot, Span<double> coefficients, out double lowerBound)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(slot);
        if (coefficients.Length != _free)
            throw new ArgumentException("The coefficient buffer must match the free variable count.", nameof(coefficients));
        foreach (var patch in _patches)
        {
            var local = slot - patch.Start;
            if ((uint)local >= patch.Count)
                continue;
            var coefficient = Math.DivRem(local, patch.Weights.Length, out var direction);
            _materializations++;
            return ReadRow(patch, coefficient, patch.Weights[direction], coefficients, out lowerBound);
        }
        throw new ArgumentOutOfRangeException(nameof(slot));
    }

    internal (DenseMatrix Coefficients, double[] LowerBounds) ReadStored()
    {
        var coefficients = new List<double>();
        var bounds = new List<double>();
        var scratch = new double[_free];
        foreach (var range in _patches)
        for (var i = 0; i < range.History.Length; i++)
        foreach (var weights in range.Weights)
        {
            if (!ReadRow(range, i, weights, scratch, out var bound))
                continue;
            coefficients.AddRange(scratch);
            bounds.Add(bound);
        }
        return (new(bounds.Count, _free, CollectionsMarshal.AsSpan(coefficients)), bounds.ToArray());
    }

    internal override void FindViolations(ReadOnlySpan<double> solution, double tolerance, ReadOnlySpan<bool> selected,
        bool accountForRounding, Span<double> scratch, List<(double Slack, int Slot)> violations)
    {
        if (solution.Length != _free || scratch.Length != _free || selected.Length != SlotCount)
            throw new ArgumentException("The scan buffers must agree with the constraint dimensions.");
        var operations = 16d * _free + 64;
        var roundoff = operations * SetbackQuadraticProgram.MachineEpsilon;
        var solutionSize = 0d;
        foreach (var variable in solution)
            solutionSize += Math.Abs(variable);
        var cheap = tolerance >= 0 && roundoff < .5 && 4 * roundoff / (1 - roundoff) <= RelativeScanBound &&
            double.IsFinite(solutionSize) && solutionSize < MaximumScanMagnitude;
        var scan = _drift.Begin(solution);
        Span<double> raw = stackalloc double[3];
        Span<double> magnitude = stackalloc double[3];

        foreach (var range in _patches)
        {
            var slot = range.Start;
            for (var coefficient = 0; coefficient < range.History.Length; coefficient++)
            {
                ref var seen = ref range.History[coefficient];
                var underflow = 0d;
                var provable = false;
                if (cheap)
                {
                    var runs = range.Runs.AsSpan(coefficient * 3 * _free, 3 * _free);
                    if (!seen.Measured)
                        Measure(range, coefficient, runs, ref seen);

                    // Normalization can underflow even when the raw arithmetic is
                    // finite. Scale the absolute floor back to unnormalized units.
                    underflow = operations * MinimumNormal * (1 + seen.Scale) * (1 + solutionSize) * 8;
                    if (seen.Scan != 0)
                    {
                        // The affine value and its absolute sum each move by at
                        // most W ||dy||∞. The factor five pays for both scans'
                        // rounding errors and the change in the relative bound.
                        var reach = 5 * _drift.Since(seen.Scan) * seen.Reach;
                        var peak = seen.Peak + reach;
                        if (double.IsFinite(peak) && peak < 1e300 && seen.Margin - reach > 2 * underflow)
                        {
                            slot += range.Weights.Length;
                            continue;
                        }
                    }

                    ReadRawCurvature(range, coefficient, runs, solution, raw, magnitude);
                    provable = seen.Regular && range.BoundedWeights && double.IsFinite(seen.Reach);
                    if (provable && EveryDirection(range, raw, magnitude, out var low, out var high) &&
                        high < 1e300 && low > 2 * RelativeScanBound * high + 2 * underflow)
                    {
                        seen.Scan = scan;
                        seen.Margin = low - 4 * RelativeScanBound * high;
                        seen.Peak = high;
                        slot += range.Weights.Length;
                        continue;
                    }
                }

                seen.Scan = 0;
                var margin = double.PositiveInfinity;
                var maximum = 0d;
                foreach (var weights in range.Weights)
                {
                    var current = slot++;
                    // Include selected rows in a reusable bound. A later scan
                    // may have a different mask and a different rounding mode.
                    if (cheap)
                    {
                        var value = 0d;
                        var size = Math.Abs(range.InsideMargin);
                        for (var k = 0; k < weights.Length; k++)
                        {
                            var weight = range.Orientation * weights[k];
                            value += weight * raw[k];
                            size += Math.Abs(weight) * magnitude[k];
                        }
                        value -= range.InsideMargin;
                        var remaining = value - 4 * RelativeScanBound * size;
                        margin = double.IsFinite(remaining) ? Math.Min(margin, remaining) : double.NegativeInfinity;
                        maximum = double.IsFinite(size) ? Math.Max(maximum, size) : double.PositiveInfinity;
                        if (seen.Regular && range.BoundedWeights &&
                            double.IsFinite(value) && double.IsFinite(size) && value > RelativeScanBound * size + underflow)
                            continue;
                    }
                    if (selected[current])
                        continue;
                    _materializations++;
                    if (!ReadRow(range, coefficient, weights, scratch, out var bound))
                        continue;
                    var slack = SetbackQuadraticProgram.GetSlack(scratch, bound, solution, accountForRounding);
                    if (slack < -tolerance)
                        violations.Add((slack, current));
                }
                if (provable && double.IsFinite(margin) && double.IsFinite(maximum))
                {
                    seen.Scan = scan;
                    seen.Margin = margin;
                    seen.Peak = maximum;
                }
            }
        }
    }

    private static void Measure(PatchRange range, int coefficient, ReadOnlySpan<double> runs, ref Seen seen)
    {
        var piece = Math.DivRem(coefficient, range.CoefficientsPerPiece, out var index);
        var free = runs.Length / 3;
        Span<double> norms = stackalloc double[3];
        seen.Regular = Math.Abs(range.Orientation) == 1;
        for (var k = 0; k < norms.Length; k++)
        {
            seen.Regular &= Math.Abs(range.Fixed[k][piece].Controls[index]) <= MaximumScanMagnitude;
            var norm = 0d;
            foreach (var value in runs.Slice(k * free, free))
            {
                var absolute = Math.Abs(value);
                seen.Regular &= absolute <= MaximumScanMagnitude;
                seen.Scale = Maximum(seen.Scale, absolute);
                norm += absolute;
            }
            norms[k] = norm;
        }
        foreach (var weights in range.Weights)
        {
            var reach = 0d;
            for (var k = 0; k < norms.Length; k++)
                reach += Math.Abs(range.Orientation * weights[k]) * norms[k];
            seen.Reach = Maximum(seen.Reach, reach);
        }
        seen.Measured = true;
    }

    private static void ReadRawCurvature(PatchRange range, int coefficient, ReadOnlySpan<double> runs,
        ReadOnlySpan<double> solution, Span<double> raw, Span<double> magnitude)
    {
        var piece = Math.DivRem(coefficient, range.CoefficientsPerPiece, out var index);
        var free = solution.Length;
        var r0 = runs[..free];
        var r1 = runs.Slice(free, free);
        var r2 = runs[(2 * free)..];
        var l = range.Fixed[0][piece].Controls[index];
        var m = range.Fixed[1][piece].Controls[index];
        var n = range.Fixed[2][piece].Controls[index];
        var a = Math.Abs(l);
        var b = Math.Abs(m);
        var c = Math.Abs(n);
        // Interleave independent accumulators, keeping free-variable order.
        for (var f = 0; f < solution.Length; f++)
        {
            var variable = solution[f];
            var x = variable * r0[f];
            var y = variable * r1[f];
            var z = variable * r2[f];
            l += x;
            m += y;
            n += z;
            a += Math.Abs(x);
            b += Math.Abs(y);
            c += Math.Abs(z);
        }
        raw[0] = l;
        raw[1] = m;
        raw[2] = n;
        magnitude[0] = a;
        magnitude[1] = b;
        magnitude[2] = c;
    }

    // convexity.rs::every_direction. For the two unit directions u,v of each
    // row, 4 uᵀSv = (u+v)ᵀS(u+v) - (u-v)ᵀS(u-v). Bound both quadratic forms by
    // the extreme eigenvalues and u·v by the widest turn, with the pinned slop.
    private static bool EveryDirection(PatchRange range, ReadOnlySpan<double> raw, ReadOnlySpan<double> magnitude,
        out double low, out double high)
    {
        var l = range.Orientation * raw[0];
        var m = range.Orientation * raw[1];
        var n = range.Orientation * raw[2];
        var size = Math.Abs(l) + Math.Abs(m) + Math.Abs(n);
        var half = .5 * (l - n);
        var root = Math.Sqrt(half * half + m * m);
        var mean = .5 * (l + n);
        var slop = 1e-14 * size;
        var least = mean - root - slop;
        var greatest = Maximum(mean + root + slop, 0);
        low = .25 * (least * (2 + 2 * range.Turn - 1e-14) - greatest * (2 - 2 * range.Turn + 1e-14))
            - slop - range.InsideMargin;
        high = (Math.Abs(range.InsideMargin) + magnitude[0] + magnitude[1] + magnitude[2]) * (1 + 1e-12);
        return least > 0 && range.Turn > -1 && double.IsFinite(low) && double.IsFinite(high);
    }

    private static bool ReadRow(PatchRange range, int coefficient, ReadOnlySpan<double> weights,
        Span<double> coefficients, out double bound)
    {
        var piece = Math.DivRem(coefficient, range.CoefficientsPerPiece, out var index);
        var free = coefficients.Length;
        var runs = range.Runs.AsSpan(coefficient * 3 * free, 3 * free);
        var r0 = runs[..free];
        var r1 = runs.Slice(free, free);
        var r2 = runs[(2 * free)..];
        var w0 = range.Orientation * weights[0];
        var w1 = range.Orientation * weights[1];
        var w2 = range.Orientation * weights[2];
        var constant = 0d;
        for (var k = 0; k < weights.Length; k++)
            constant += range.Orientation * weights[k] * range.Fixed[k][piece].Controls[index];
        var largest = 0d;
        for (var f = 0; f < coefficients.Length; f++)
        {
            var value = 0d;
            value += w0 * r0[f];
            value += w1 * r1[f];
            value += w2 * r2[f];
            coefficients[f] = value;
            largest = Maximum(largest, Math.Abs(value));
        }
        bound = 0;
        // This row has no free height. Its fixed curvature is the certificate's responsibility.
        if (!(largest > CoefficientThreshold * range.Scale))
            return false;
        for (var f = 0; f < coefficients.Length; f++)
            coefficients[f] /= largest;
        bound = (-constant + range.InsideMargin) / largest;
        return true;
    }

    // Preserve the pinned comparison's handling of unordered values in the exact fallback.
    private static double Maximum(double a, double b) => a > b ? a : b;
}
