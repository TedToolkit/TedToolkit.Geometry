// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts doc/src/tspline_surface.rs::nearest_point, cad-geom/src/vec_geom.rs::nearest_point
// and engine/src/cmd/surface_tspline.rs::move_points in the local cage frame.

namespace TedToolkit.Geometry;

public sealed partial class TSplineSurface3d
{
    /// <summary>Locates the visible control nearest a point in the coordinate system of the cage.</summary>
    /// <param name="pick">The position to match in model units.</param>
    /// <returns>The index in <see cref="ControlPoints"/> of the first nearest visible control,
    /// or null if every distance is nonfinite.</returns>
    /// <remarks>There is no hit radius. The index belongs to this net and can change after a split or merge.</remarks>
    /// <exception cref="NotSupportedException">This surface exceeds the local editing limits.</exception>
    public int? GetNearestControlPointIndex(Point3d pick)
    {
        RequireEditableCage();
        return NearestVisibleControl(pick, GetFrameVertices());
    }

    /// <summary>Offsets each distinct visible control picked by position, including its share of the hidden frame.</summary>
    /// <param name="picks">One through 16,384 model points in the coordinates of the cage.</param>
    /// <param name="offset">The same finite displacement for every picked control.</param>
    /// <returns>A new cage with the same mesh and weights.</returns>
    /// <remarks>All picks resolve against the original control positions before the first control moves.</remarks>
    /// <exception cref="ArgumentException">The count, offset or a pick is invalid, or two picks hit the same control.</exception>
    /// <exception cref="NotSupportedException">The source or edited net exceeds the local editing limits.</exception>
    public TSplineSurface3d MovePickedControlPoints(ReadOnlySpan<Point3d> picks, Vector3d offset)
    {
        if (!offset.IsFinite)
            throw new ArgumentException("The displacement must be finite.", nameof(offset));
        return MoveControlPoints(ResolveControlPicks(picks, offset, default));
    }

    /// <summary>Moves the nearest visible controls to their respective target positions.</summary>
    /// <param name="picks">One through 16,384 positions picking distinct controls of the original cage.</param>
    /// <param name="targets">One position per pick in the same coordinates, in pick order.</param>
    /// <returns>A new cage with offsets computed from the picked controls and shared with their frame vertices.</returns>
    /// <exception cref="ArgumentException">Counts differ, an input is invalid or two picks hit the same control.</exception>
    /// <exception cref="NotSupportedException">The source or edited net exceeds the local editing limits.</exception>
    public TSplineSurface3d MovePickedControlPointsTo(ReadOnlySpan<Point3d> picks, ReadOnlySpan<Point3d> targets)
    {
        if (targets.Length != picks.Length)
            throw new ArgumentException("Each pick needs its own target.", nameof(targets));
        return MoveControlPoints(ResolveControlPicks(picks, default, targets));
    }

    private TSplineControlShift[] ResolveControlPicks(ReadOnlySpan<Point3d> picks, Vector3d offset, ReadOnlySpan<Point3d> targets)
    {
        if (picks.Length is < 1 or > MaximumAuthoredPoints)
            throw new ArgumentException("Pick one through 16,384 controls in a single move.", nameof(picks));
        RequireEditableCage();
        var hidden = GetFrameVertices();
        var selected = new bool[hidden.Length];
        var moves = new TSplineControlShift[picks.Length];
        for (var i = 0; i < picks.Length; i++)
        {
            if (NearestVisibleControl(picks[i], hidden) is not { } vertex)
                throw new ArgumentException("No visible control is at a finite distance from this pick.", nameof(picks));
            if (selected[vertex])
                throw new ArgumentException($"Two picks reach control {vertex}. Pick each control only once.", nameof(picks));
            selected[vertex] = true;
            var shift = targets.IsEmpty ? offset : targets[i].OffsetFrom(_points[vertex]);
            if (!shift.IsFinite)
                throw new ArgumentException("Each target must give a finite displacement.", nameof(targets));
            moves[i] = new(vertex, shift);
        }
        return moves;
    }

    private int? NearestVisibleControl(Point3d pick, bool[] hidden)
    {
        var best = double.PositiveInfinity;
        int? chosen = null;
        for (var k = 0; k < _points.Length; k++)
        {
            if (hidden[k])
                continue;
            // Vec3Geom::dist compares the rounded square roots. Squared
            // distances can distinguish a pair that ties after projection.
            var distance = Math.Sqrt(_points[k].OffsetFrom(pick).LengthSquared);
            if (distance < best)
            {
                best = distance;
                chosen = k;
            }
        }
        return chosen;
    }
}
