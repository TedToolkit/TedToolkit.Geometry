// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts RunOut::backing_slabs in solidcore/src/blend/run_out.rs.

namespace TedToolkit.Geometry;

/// <summary>Represents a slab behind a concave blend support face and its extension displacement.</summary>
/// <param name="Frame">The slab frame with X along the guide and Z along the face's outward normal.</param>
/// <param name="Rectangle">The footprint of the clipping prism in the slab frame.</param>
/// <param name="Levels">The lower and upper signed Z coordinates in model units.</param>
/// <param name="Shift">The world displacement applied to the clipped slab to carry it past the face.</param>
public readonly record struct BrepBlendBackingSlab(Frame3d Frame, Bounds2d Rectangle, ParameterInterval Levels, Vector3d Shift);

public sealed partial record BrepBlendRunOutPlan
{
    /// <summary>Gets the backing slabs behind the two faces of this concave run-out.</summary>
    /// <returns>The representable slabs in section contact order, or an empty array for a convex plan.</returns>
    /// <remarks>The slab footprint and levels are local to its frame. World-space clipping checks placement against the body.</remarks>
    public BrepBlendBackingSlab[] GetBackingSlabs()
    {
        var across = To - From;
        var depth = 2 * Reach;
        if (!IsConcave || !(across > 0 && depth > 0 && double.IsFinite(2 * across) && double.IsFinite(depth)) ||
            !Frame.Origin.IsFinite || Frame.CheckAxes() != FrameAxisIssues.None)
            return [];

        var second = Section switch
        {
            BrepBlendRunOutSection.Triangle triangle => triangle.SecondContact,
            BrepBlendRunOutSection.Round round => round.SecondContact,
            _ => default,
        };
        var x = Frame.XAxis;
        var y = Frame.YAxis;
        if (!x.Scale(second.X).Add(y.Scale(second.Y)).TryNormalizeDirection(out var secondDirection))
            return [];

        var along = Frame.ZAxis;
        var rectangle = new Bounds2d(From, -across, To, across);
        var levels = new ParameterInterval(-depth, 0);
        var gap = Reach * 1e-3;
        if (CreateSlab(y) is not { } first)
            return [];

        // Project the first contact direction off the second contact to point into the concave wedge.
        var acrossSecond = x.Subtract(secondDirection.Scale(x.Dot(secondDirection)));
        return acrossSecond.TryNormalizeDirection(out var secondNormal) && CreateSlab(secondNormal) is { } last
            ? [first, last] : [first];

        BrepBlendBackingSlab? CreateSlab(Vector3d normal)
        {
            var origin = Frame.Origin.Along(normal, -gap);
            return Frame3d.TryReadOrthonormalAxes(origin, along, normal.Cross(along), out var frame)
                ? new(frame, rectangle, levels, normal.Scale(depth)) : null;
        }
    }
}
