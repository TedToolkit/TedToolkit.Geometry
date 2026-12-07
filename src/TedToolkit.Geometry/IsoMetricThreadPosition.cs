// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the ISO 965-1 tolerance positions from solidcore/src/threads/metric/iso965.rs.

namespace TedToolkit.Geometry;

/// <summary>The case-sensitive ISO 965-1 position that defines a thread's fundamental deviation.</summary>
public enum IsoMetricThreadPosition
{
    /// <summary>The internal position G.</summary>
    InternalG,
    /// <summary>The internal position H with zero deviation.</summary>
    InternalH,
    /// <summary>The external position e.</summary>
    ExternalE,
    /// <summary>The external position f.</summary>
    ExternalF,
    /// <summary>The external position g.</summary>
    ExternalG,
    /// <summary>The external position h with zero deviation.</summary>
    ExternalH,
}
