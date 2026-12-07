// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/blend/room.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Measures the available round-band radius along a portable straight edge between two planar faces.</summary>
    /// <param name="body">The portable body whose tables supply the edge and vertex IDs.</param>
    /// <param name="edge">The edge between the two faces.</param>
    /// <param name="start">The endpoint from which the station fractions are measured.</param>
    /// <param name="stations">Station fractions strictly between zero and one.</param>
    /// <returns>The end classifications and bounds in the supplied station order.</returns>
    /// <seealso cref="Brep.GetRoundBandRoom"/>
    public static RoundBandCapacity GetRoundBandRoom(BrepRecord body, BrepEdgeId edge, BrepVertexId start,
        ReadOnlySpan<double> stations) => BrepConverter.ToKernel(body).GetRoundBandRoom(edge, start, stations);
}
