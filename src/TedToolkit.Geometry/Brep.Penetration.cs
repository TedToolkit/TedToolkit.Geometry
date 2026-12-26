// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-kernel/src/query/contact.rs::penetration and penetration_decided.

namespace TedToolkit.Geometry;

/// <summary>Encloses the deepest point of either boundary inside the other solid's material.</summary>
/// <param name="LowerBound">A nonnegative proved depth in model units.</param>
/// <param name="UpperBound">A conservative ceiling on the depth in model units.</param>
public readonly record struct BrepPenetrationDepth(double LowerBound, double UpperBound)
{
    /// <summary>Checks whether the bracket proves shallow contact or a sufficiently resolved deeper intrusion.</summary>
    /// <param name="tolerance">A finite positive contact threshold in model units.</param>
    /// <returns>True for an upper bound at most the threshold, or a lower bound strictly above
    /// the threshold with an upper bound at most the rounded sum of that lower bound and one eighth of the threshold.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The threshold is invalid.</exception>
    public bool IsResolved(double tolerance)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        return LowerBound >= 0 && UpperBound >= LowerBound && double.IsFinite(UpperBound) &&
            (UpperBound <= tolerance || LowerBound > tolerance && UpperBound <= LowerBound + tolerance * .125);
    }
}

/// <summary>The caller's penetration work allowance ran out before the next poll.</summary>
public sealed class BrepPenetrationWorkLimitException : InvalidOperationException
{
    internal BrepPenetrationWorkLimitException(int limit) : base($"The penetration query exhausted its {limit} work polls.") =>
        Limit = limit;

    /// <summary>Gets the supplied number of work polls.</summary>
    public int Limit { get; }
}

public sealed partial class Brep
{
    /// <summary>Encloses the greatest distance from a boundary point inside the other solid to its boundary.</summary>
    /// <param name="other">The second closed manifold solid.</param>
    /// <param name="tolerance">A finite positive resolution threshold in model units.</param>
    /// <param name="cancellationToken">Cancels the query.</param>
    /// <returns>The maximum of the two directed depth enclosures, or null for an unsupported procedural definition.</returns>
    /// <remarks>Coincident boundaries have zero depth. A contained solid contributes its boundary clearance.
    /// Call <see cref="BrepPenetrationDepth.IsResolved"/> before making a decision. Full spheres and selected
    /// coaxial cylinders admit analytic enclosures. Affine planar faces use supporting slabs and trim witnesses.
    /// Other spline charts can leave a broad enclosure.</remarks>
    /// <exception cref="ArgumentNullException">The second body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="InvalidOperationException">A body is not a closed manifold solid.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public BrepPenetrationDepth? GetPenetrationDepth(Brep other, double tolerance, CancellationToken cancellationToken = default) =>
        NativePreparedBrepContact.Penetration(this, other, tolerance, new(int.MaxValue, cancellationToken));
}
