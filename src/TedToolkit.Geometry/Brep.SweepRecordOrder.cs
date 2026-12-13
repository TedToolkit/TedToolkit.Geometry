// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Retains the swept face list read by solidcore-convert/src/brep/record.rs::split_touching.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal ImmutableArray<BrepFaceId> SweepRecordFaceOrder { get; private init; }
    internal bool SweepRecordScalePlaneCharts { get; private init; }

    private Brep WithSweepRecordOrder(BrepFaceId[] faces, bool scalePlaneCharts = false) =>
        new(_vertices, _edges, _loops, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance)
        {
            SweepRecordFaceOrder = [.. faces],
            SweepRecordScalePlaneCharts = scalePlaneCharts,
        };
}
