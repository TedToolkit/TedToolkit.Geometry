// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts intermittent-bead spans in SolidCore's surface/procedural_blend/bead.rs. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A directed weld segment measured as fractions of the joint's total length.</summary>
/// <param name="StartFraction">The fraction at its start.</param>
/// <param name="EndFraction">The fraction at its end.</param>
public readonly record struct WeldBeadSpan(double StartFraction, double EndFraction)
{
    /// <summary>Gets the span for a bead along the entire edge.</summary>
    public static WeldBeadSpan Whole => new(0, 1);

    /// <summary>Gets the fraction of the joint covered by this span.</summary>
    public double Share => EndFraction - StartFraction;

    /// <summary>Validates spans and joins consecutive spans with a shared endpoint.</summary>
    /// <param name="spans">The spans in increasing order along the edge.</param>
    /// <param name="normalized">The contiguous groups, or an empty array on refusal.</param>
    /// <returns>True when at least one span lies inside [0, 1], all have positive length and none overlap.</returns>
    public static bool TryNormalize(ReadOnlySpan<WeldBeadSpan> spans, out ImmutableArray<WeldBeadSpan> normalized)
    {
        normalized = [];
        if (spans.IsEmpty)
            return false;
        var result = ImmutableArray.CreateBuilder<WeldBeadSpan>(spans.Length);
        foreach (var span in spans)
        {
            if (!(span.StartFraction >= 0 && span.StartFraction < span.EndFraction && span.EndFraction <= 1) ||
                (result.Count != 0 && span.StartFraction < result[^1].EndFraction))
                return false;
            if (result.Count != 0 && span.StartFraction == result[^1].EndFraction)
                result[^1] = result[^1] with { EndFraction = span.EndFraction };
            else
                result.Add(span);
        }
        normalized = result.ToImmutable();
        return true;
    }
}
