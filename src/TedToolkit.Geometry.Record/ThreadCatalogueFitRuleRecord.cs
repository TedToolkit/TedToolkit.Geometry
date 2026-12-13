// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts FitRule in solidcore-record/src/threads.rs.

namespace TedToolkit.Geometry.Record;

/// <summary>Determines how the thread catalogue fits a size to a measured hole.</summary>
public enum ThreadCatalogueFitRuleRecord
{
    /// <summary>Prefers the major diameter the hole is drawn at, then the nearest tap drill.</summary>
    Nominal,
    /// <summary>Uses the nearest tap drill for every hole.</summary>
    DrillOnly,
}
