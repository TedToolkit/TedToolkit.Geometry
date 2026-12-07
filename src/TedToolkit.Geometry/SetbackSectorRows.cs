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

    private readonly record struct PatchRange(int Start, int Count, SetbackSectorPatch Patch, int CoefficientsPerPiece, double[][] Weights);

    private readonly int _free;
    private readonly PatchRange[] _patches;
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
            ranges[i] = new(start, count, patch, coefficients, weights);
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
            var piece = Math.DivRem(coefficient, patch.CoefficientsPerPiece, out var index);
            _materializations++;
            return ReadRow(patch, piece, index, patch.Weights[direction], coefficients, out lowerBound);
        }
        throw new ArgumentOutOfRangeException(nameof(slot));
    }

    internal (DenseMatrix Coefficients, double[] LowerBounds) ReadStored()
    {
        var coefficients = new List<double>();
        var bounds = new List<double>();
        var scratch = new double[_free];
        foreach (var range in _patches)
        for (var piece = 0; piece < range.Patch.Pieces.Fixed[0].Length; piece++)
        for (var i = 0; i < range.CoefficientsPerPiece; i++)
        foreach (var weights in range.Weights)
        {
            if (!ReadRow(range, piece, i, weights, scratch, out var bound))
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
        Span<double> raw = stackalloc double[3];
        Span<double> magnitude = stackalloc double[3];

        foreach (var range in _patches)
        {
            var patch = range.Patch;
            var slot = range.Start;
            for (var piece = 0; piece < patch.Pieces.Fixed[0].Length; piece++)
            for (var coefficient = 0; coefficient < range.CoefficientsPerPiece; coefficient++)
            {
                var rawScale = 0d;
                var regular = cheap && Math.Abs(patch.Orientation) == 1;
                if (cheap)
                    regular &= ReadRawCurvature(patch.Pieces, piece, coefficient, solution, raw, magnitude, out rawScale);

                // Normalization can underflow even when the raw arithmetic is
                // finite. Scale the absolute floor back to unnormalized units.
                var underflow = operations * MinimumNormal * (1 + rawScale) * (1 + solutionSize) * 8;
                foreach (var weights in range.Weights)
                {
                    var current = slot++;
                    if (selected[current] || regular && IsProvedSatisfied(patch, weights, raw, magnitude, underflow))
                        continue;
                    _materializations++;
                    if (!ReadRow(range, piece, coefficient, weights, scratch, out var bound))
                        continue;
                    var slack = SetbackQuadraticProgram.GetSlack(scratch, bound, solution, accountForRounding);
                    if (slack < -tolerance)
                        violations.Add((slack, current));
                }
            }
        }
    }

    private static bool ReadRawCurvature(SetbackSectorPieces pieces, int piece, int index, ReadOnlySpan<double> solution,
        Span<double> raw, Span<double> magnitude, out double scale)
    {
        scale = 0;
        var regular = true;
        for (var k = 0; k < raw.Length; k++)
        {
            var initial = pieces.Fixed[k][piece].Controls[index];
            regular &= Math.Abs(initial) <= MaximumScanMagnitude;
            var value = initial;
            var size = Math.Abs(initial);
            for (var f = 0; f < solution.Length; f++)
            {
                var coefficient = pieces.Free[k * solution.Length + f][piece].Controls[index];
                var absolute = Math.Abs(coefficient);
                regular &= absolute <= MaximumScanMagnitude;
                scale = Maximum(scale, absolute);
                var term = solution[f] * coefficient;
                value += term;
                size += Math.Abs(term);
            }
            raw[k] = value;
            magnitude[k] = size;
        }
        return regular;
    }

    private static bool IsProvedSatisfied(SetbackSectorPatch patch, ReadOnlySpan<double> weights, ReadOnlySpan<double> raw,
        ReadOnlySpan<double> magnitude, double underflow)
    {
        var value = 0d;
        var size = Math.Abs(patch.InsideMargin);
        for (var k = 0; k < weights.Length; k++)
        {
            if (!(Math.Abs(weights[k]) <= 2))
                return false;
            var weight = patch.Orientation * weights[k];
            value += weight * raw[k];
            size += Math.Abs(weight) * magnitude[k];
        }
        value -= patch.InsideMargin;
        return double.IsFinite(value) && double.IsFinite(size) && value > RelativeScanBound * size + underflow;
    }

    private static bool ReadRow(PatchRange range, int piece, int index, ReadOnlySpan<double> weights,
        Span<double> coefficients, out double bound)
    {
        var patch = range.Patch;
        var pieces = patch.Pieces;
        var constant = 0d;
        for (var k = 0; k < weights.Length; k++)
            constant += patch.Orientation * weights[k] * pieces.Fixed[k][piece].Controls[index];
        var largest = 0d;
        for (var f = 0; f < coefficients.Length; f++)
        {
            var value = 0d;
            for (var k = 0; k < weights.Length; k++)
                value += patch.Orientation * weights[k] * pieces.Free[k * coefficients.Length + f][piece].Controls[index];
            coefficients[f] = value;
            largest = Maximum(largest, Math.Abs(value));
        }
        bound = 0;
        // This row has no free height. Its fixed curvature is the certificate's responsibility.
        if (!(largest > CoefficientThreshold * pieces.Scale))
            return false;
        for (var f = 0; f < coefficients.Length; f++)
            coefficients[f] /= largest;
        bound = (-constant + patch.InsideMargin) / largest;
        return true;
    }

    // Preserve the pinned comparison's handling of unordered values in the exact fallback.
    private static double Maximum(double a, double b) => a > b ? a : b;
}
