// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-forms/src/form_clearance/raise.rs::{Row,least_raises}. See NOTICE.

namespace TedToolkit.Geometry;

public static partial class FormTargetPull
{
    // One watched place. A negative lift lowers it, and a negative need
    // allows it to fall. The caller retains the rows in observation order.
    internal readonly record struct RaiseRow((int Index, double Lift)[] Weights, double Need);

    // Hildreth's cyclic projections for the least squared total motion.
    // These are proposals for the next clearance check. Conflicting rows
    // can use every sweep and still leave some places short of their goal.
    internal static double[] LeastRaises(ReadOnlySpan<RaiseRow> rows, int count, double cap,
        CancellationToken cancellationToken = default)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(count);
        if (!(cap >= 0 && double.IsFinite(cap)))
            throw new ArgumentOutOfRangeException(nameof(cap));

        var squares = new double[rows.Length];
        for (var i = 0; i < rows.Length; i++)
            foreach (var (_, lift) in rows[i].Weights.AsSpan())
                squares[i] += lift * lift;

        var duals = new double[rows.Length];
        var bounds = new double[count];
        var raises = new double[count];
        for (var sweep = 0; sweep < 2_000; sweep++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var largest = 0d;
            for (var i = 0; i < rows.Length; i++)
            {
                var square = squares[i];
                if (!(square > 1e-12))
                    continue;
                var (weights, need) = rows[i];
                var achieved = 0d;
                foreach (var (index, lift) in weights.AsSpan())
                    achieved += lift * ((uint)index < (uint)count ? raises[index] : 0);
                var next = double.MaxNumber(duals[i] + (need - achieved) / square, 0);
                var change = next - duals[i];
                if (change == 0)
                    continue;
                duals[i] = next;
                foreach (var (index, lift) in weights.AsSpan())
                {
                    if ((uint)index >= (uint)count)
                        continue;
                    var step = change * lift;
                    raises[index] += step;
                    largest = double.MaxNumber(largest, Math.Abs(step));
                }
            }

            // The opposing bound rows share one correction per variable.
            // Undo it before projecting again so a bound can release.
            for (var i = 0; i < count; i++)
            {
                var free = raises[i] - bounds[i];
                var held = Math.Min(double.MaxNumber(free, 0), cap);
                largest = double.MaxNumber(largest, Math.Abs(held - raises[i]));
                bounds[i] = held - free;
                raises[i] = held;
            }
            if (largest <= 1e-9)
                break;
        }
        return raises;
    }
}
