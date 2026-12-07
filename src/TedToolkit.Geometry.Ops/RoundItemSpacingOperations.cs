// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/hole_spacing.rs.

namespace TedToolkit.Geometry.Ops;

/// <summary>Measures the projected spacing of round geometric features.</summary>
public static class RoundItemSpacingOperations
{
    /// <inheritdoc cref="RoundItemSpacing.Measure"/>
    public static RoundItemSpacingResult Measure(ReadOnlySpan<RoundItem> items) => RoundItemSpacing.Measure(items);
}
