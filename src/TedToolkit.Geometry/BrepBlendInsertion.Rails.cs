// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts session/insertion.rs::with_insertion_geometry to immutable target snapshots.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class BrepBlendInsertion
{
    private BrepBlendInsertion(BrepBlendInsertion previous, Brep updatedTarget)
    {
        _context = previous._context;
        _target = updatedTarget;
        _pseudo = previous._pseudo;
        _intermediate = previous._intermediate;
        Curves = previous.Curves;
    }

    /// <summary>Inserts a retained rail into the target and carries the live session geometry into the next view.</summary>
    /// <remarks>The source rail must belong to the intermediate fillet face. Face and edge slots in the two operands
    /// are local to their respective bodies. A failed insertion leaves the original view available.</remarks>
    public bool TryImprintRail(BrepInsertionFace support, BrepInsertionFace fillet, BrepEdgeId rail,
        [NotNullWhen(true)] out BrepBlendInsertion? updated, [NotNullWhen(true)] out BrepRetainedRailImprint? imprint,
        double tolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(support);
        ArgumentNullException.ThrowIfNull(fillet);
        if (support.Role != BrepInsertionBody.Target || fillet.Role != BrepInsertionBody.Intermediate)
            throw new ArgumentException("A rail imprint needs a target support and an intermediate fillet face.");
        ResolveFace(support);
        ResolveFace(fillet);
        updated = null;
        if (!_target.TryImprintRetainedFilletRail(support.Face, _intermediate, fillet.Face, rail,
                out imprint, tolerance, cancellationToken))
            return false;
        updated = new(this, imprint.Target);
        return true;
    }
}