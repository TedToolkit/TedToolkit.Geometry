// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts fit in solidcore-ops/src/threads.rs.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class ThreadCatalogueOperations
{
    /// <summary>Selects a catalogue designation for a measured shaft or hole.</summary>
    /// <param name="item">The catalogue item from which to select a size.</param>
    /// <param name="diameterMillimetres">The measured diameter in millimetres.</param>
    /// <param name="side">Whether the diameter describes a shaft or a hole.</param>
    /// <param name="rule">How to select a size for a hole. A shaft uses the nearest basic major diameter.</param>
    /// <param name="designation">The selected designation on success, otherwise null.</param>
    /// <returns>Whether the catalogue found a size. A nonpositive or nonfinite diameter gives no size.</returns>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="item"/>, <paramref name="side"/> or <paramref name="rule"/> is unrecognized.</exception>
    public static bool TryFit(ThreadItemRecord item, double diameterMillimetres, ThreadSideRecord side,
        ThreadCatalogueFitRuleRecord rule, [NotNullWhen(true)] out string? designation)
    {
        var kernelItem = ThreadCatalogueConverter.ToKernel(item);
        var kernelSide = ThreadGrooveConverter.ToKernel(side);
        var kernelRule = rule switch
        {
            ThreadCatalogueFitRuleRecord.Nominal => ThreadCatalogueFitRule.Nominal,
            ThreadCatalogueFitRuleRecord.DrillOnly => ThreadCatalogueFitRule.DrillOnly,
            _ => throw new ArgumentOutOfRangeException(nameof(rule), rule, "The fit rule is unrecognized."),
        };
        var found = ThreadCatalogue.TryFit(kernelItem, diameterMillimetres, kernelSide, kernelRule, out var thread);
        designation = found ? thread.Designation : null;
        return found;
    }
}
