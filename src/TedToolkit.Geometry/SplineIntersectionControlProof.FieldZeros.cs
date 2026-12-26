// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Bounds zero exclusion for analytic fields and continued edges in solidcore-ssi/src/patches/trace2d.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal sealed partial class SplineIntersectionControlProof
{
    internal sealed class FieldZeroProof(int degreeU, int degreeV, Interval[] coefficients)
    {
        private const int MaximumDepth = 20;
        private const int MaximumCells = 8192;
        private const long MaximumMidpoints = 2_000_000;

        internal static FieldZeroProof Unresolved { get; } = new(0, 0, []);

        internal bool ProvesEmpty(bool continuesAfterU, bool continuesAfterV, CancellationToken cancellationToken)
        {
            if (coefficients.Length == 0)
                return false;
            var pending = new Stack<Cell>();
            pending.Push(new(coefficients, 0, continuesAfterU, continuesAfterV));
            var budget = MaximumCells;
            var midpointBudget = MaximumMidpoints;
            while (pending.TryPop(out var cell))
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (--budget < 0)
                    return false;
                if (HasSingleSign(cell))
                    continue;
                if (cell.Depth == MaximumDepth || HasOppositeCornerSigns(cell.Controls))
                    return false;

                var variesU = Varies(cell.Controls, alongU: true);
                var variesV = Varies(cell.Controls, alongU: false);
                if (!(variesU || variesV))
                    return false;
                var alongU = variesU && (!variesV || cell.Depth % 2 == 0);
                var degree = alongU ? degreeU : degreeV;
                var lines = (alongU ? degreeV : degreeU) + 1;
                midpointBudget -= (long)lines * degree * (degree + 1) / 2;
                if (midpointBudget < 0)
                    return false;
                var (lower, upper) = Split(cell.Controls, alongU, cancellationToken);
                // Only edges of the original cell may be suppressed. A zero on an
                // artificial subdivision boundary belongs to the original zero set.
                pending.Push(new(upper, cell.Depth + 1, cell.IgnoreUpperU, cell.IgnoreUpperV));
                pending.Push(new(lower, cell.Depth + 1, !alongU && cell.IgnoreUpperU, alongU && cell.IgnoreUpperV));
            }
            return true;
        }

        private bool HasSingleSign(Cell cell)
        {
            var positive = true;
            var negative = true;
            for (var u = 0; u <= degreeU; u++)
            for (var v = 0; v <= degreeV; v++)
            {
                var coefficient = cell.Controls[u * (degreeV + 1) + v];
                if (!coefficient.IsFinite)
                    return false;
                // All Bernstein weights are nonnegative. Every owned point has at
                // least one retained corner with strictly positive weight, even at
                // a repeated zero on a shared high edge such as (1 - u)^2.
                var retainedCorner = (u == 0 || u == degreeU && !cell.IgnoreUpperU) &&
                    (v == 0 || v == degreeV && !cell.IgnoreUpperV);
                positive &= retainedCorner ? coefficient.Low > 0 : coefficient.Low >= 0;
                negative &= retainedCorner ? coefficient.High < 0 : coefficient.High <= 0;
                if (!(positive || negative))
                    return false;
            }
            return positive || negative;
        }

        private bool HasOppositeCornerSigns(Interval[] controls)
        {
            var positive = false;
            var negative = false;
            var lastU = degreeU * (degreeV + 1);
            foreach (var index in new[] { 0, degreeV, lastU, lastU + degreeV })
            {
                positive |= controls[index].Low > 0;
                negative |= controls[index].High < 0;
            }
            return positive && negative;
        }

        private bool Varies(Interval[] controls, bool alongU)
        {
            var countU = alongU ? degreeU : degreeU + 1;
            var countV = alongU ? degreeV + 1 : degreeV;
            var stride = alongU ? degreeV + 1 : 1;
            for (var u = 0; u < countU; u++)
            for (var v = 0; v < countV; v++)
            {
                var index = u * (degreeV + 1) + v;
                if (controls[index] != controls[index + stride])
                    return true;
            }
            return false;
        }

        private (Interval[] Lower, Interval[] Upper) Split(Interval[] controls, bool alongU, CancellationToken cancellationToken)
        {
            var degree = alongU ? degreeU : degreeV;
            var lines = (alongU ? degreeV : degreeU) + 1;
            var stride = alongU ? degreeV + 1 : 1;
            var step = alongU ? 1 : degreeV + 1;
            var lower = new Interval[controls.Length];
            var upper = new Interval[controls.Length];
            var work = new Interval[degree + 1];
            for (var line = 0; line < lines; line++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var start = line * step;
                for (var i = 0; i <= degree; i++)
                    work[i] = controls[start + i * stride];
                for (var remaining = degree; remaining >= 0; remaining--)
                {
                    lower[start + (degree - remaining) * stride] = work[0];
                    upper[start + remaining * stride] = work[remaining];
                    for (var i = 0; i < remaining; i++)
                        work[i] = Midpoint(work[i], work[i + 1]);
                }
            }
            return (lower, upper);
        }

        private readonly record struct Cell(Interval[] Controls, int Depth, bool IgnoreUpperU, bool IgnoreUpperV);
    }
}
