// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/shell.rs::ray_faces, ray_fire_inner and topology/brep/p6.rs::fire_nest_ray.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Fires a ray only at the distinct boundary faces of one shell.</summary>
    /// <param name="shell">The target shell in this body.</param>
    /// <param name="origin">The finite starting point, in model coordinates.</param>
    /// <param name="direction">A finite nonzero ray direction, normalized before measuring distance.</param>
    /// <param name="tolerance">The finite nonnegative zone used to find contacts.</param>
    /// <returns>The selected contact and the region on its origin side. A miss has no region or hit.
    /// A start hit supplies the measured distance and origin-scaled refusal tolerance.</returns>
    /// <remarks>A face with both sides in the same shell contributes no boundary. Wire and vertex
    /// shells have no target faces. Distances tied within 1e-6 use the nearest face contact.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The shell ID or tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">The origin or direction is invalid.</exception>
    /// <exception cref="ArithmeticException">The geometric search cannot be resolved at the available precision.</exception>
    public BrepRayResult RayFireAtShell(BrepShellId shell, Point3d origin, Vector3d direction,
        double tolerance = RayDefaultTolerance)
    {
        if ((uint)shell.Index >= _shells.Length)
            throw new ArgumentOutOfRangeException(nameof(shell));
        if (!origin.IsFinite)
            throw new ArgumentException("A finite origin is required.", nameof(origin));
        if (!direction.TryNormalizeDirection(out var unit))
            throw new ArgumentException("A finite nonzero direction is required.", nameof(direction));
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        var uses = GetShell(shell).Faces;
        if (uses.IsEmpty)
            return default;
        var owners = ReadFaceSideShells();
        var seen = new HashSet<BrepFaceId>();
        var faces = new List<int>();
        foreach (var use in uses)
        {
            var mate = 2 * use.Face.Index + (use.IsReversed ? 0 : 1);
            if (seen.Add(use.Face) && owners[mate] != shell.Index)
                faces.Add(use.Face.Index);
        }
        if (faces.Count == 0)
            return default;

        var bounds = GetRayBounds();
        var radius = bounds.Max.OffsetFrom(bounds.Midpoint).Length;
        var tip = origin.Along(unit, 3.01 * radius);
        if (!tip.OffsetFrom(origin).TryNormalizeDirection(out var normalized))
            throw new ArgumentException("The direction collapses over the shell search scale.", nameof(direction));
        var ray = new Line3d(origin, normalized);
        var padding = tolerance + RayEffectiveZero * (1 + origin.MaximumMagnitude);
        if (GetRaySearchLimit(ray, bounds, padding) is not { } distance)
            return default;
        var preparation = PrepareRayQueries();
        var contacts = new List<RayContact>();
        CollectRayFaces(ray, distance, tolerance, tolerance, contacts, preparation, [.. faces]);
        return contacts.Count == 0 ? default : ResolveRayContact(ray, contacts, 1e-6, preparation);
    }

    internal readonly record struct NestingRayAttempt(bool? IsInside, BrepRayStartHit? HitAtStart = null);

    internal static NestingRayAttempt FireNestingRay(Point3d origin, Vector3d direction,
        Func<Point3d, Vector3d, NestingRayAttempt> fire)
    {
        var result = fire(origin, direction);
        return result.HitAtStart.HasValue ? fire(origin, direction.Scale(-1)) : result;
    }
}
