// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/edge_contacts.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Collects the straight edges with exactly two planar adjacent faces in a portable body.</summary>
    /// <param name="body">The body to query.</param>
    /// <param name="tolerance">The positive, finite length and straightness tolerance.</param>
    /// <returns>The candidate edges. Their edge and face IDs index the input record.</returns>
    /// <exception cref="ArgumentNullException">The record is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    public static BrepPlanarSideEdge[] GetPlanarSideEdges(BrepRecord body, double tolerance = Brep.DefaultTolerance)
    {
        ArgumentNullException.ThrowIfNull(body);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        return BrepConverter.ToKernel(body).GetPlanarSideEdges(tolerance);
    }

    /// <summary>Finds inside-corner contact runs between an edge source and the planar faces of a portable body.</summary>
    /// <param name="body">The receiving body.</param>
    /// <param name="edges">The planar-sided edges of another body.</param>
    /// <param name="reach">The maximum finite, nonnegative absolute gap.</param>
    /// <param name="tolerance">The positive, finite trim and minimum run length tolerance.</param>
    /// <returns>Each qualifying run. Its receiving face ID indexes the input record.</returns>
    /// <exception cref="ArgumentNullException">The record is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The reach or tolerance is invalid.</exception>
    public static BrepEdgeOnFace[] FindEdgesOnFaces(BrepRecord body, ReadOnlySpan<BrepPlanarSideEdge> edges, double reach,
        double tolerance = Brep.DefaultTolerance)
    {
        ArgumentNullException.ThrowIfNull(body);
        if (!(reach >= 0 && double.IsFinite(reach)))
            throw new ArgumentOutOfRangeException(nameof(reach));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        return BrepConverter.ToKernel(body).FindEdgesOnFaces(edges, reach, tolerance);
    }

    /// <inheritdoc cref="Brep.FindFlushEdgeContacts"/>
    public static BrepFlushEdgeContact[] FindFlushEdgeContacts(ReadOnlySpan<BrepPlanarSideEdge> first,
        ReadOnlySpan<BrepPlanarSideEdge> second, double reach, double tolerance = Brep.DefaultTolerance) =>
        Brep.FindFlushEdgeContacts(first, second, reach, tolerance);

    /// <summary>Finds which parts of a straight contact run a portable body leaves open.</summary>
    /// <param name="body">The body that can obstruct the run.</param>
    /// <param name="run">The finite, nonzero segment, endpoint gaps, and air direction.</param>
    /// <param name="tolerance">The positive, finite minimum length for returning an open stretch.</param>
    /// <returns>The open stretches, in run order.</returns>
    /// <exception cref="ArgumentNullException">The record is null.</exception>
    /// <exception cref="ArgumentException">A run endpoint, gap, or direction is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    public static BrepOpenContactStretch[] FindOpenContactStretches(BrepRecord body, BrepContactRun run,
        double tolerance = Brep.DefaultTolerance)
    {
        ArgumentNullException.ThrowIfNull(body);
        return BrepConverter.ToKernel(body).FindOpenContactStretches(run, tolerance);
    }
}
