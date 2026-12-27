// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts doc/src/tspline_surface.rs::nearest_point, cad-geom/src/vec_geom.rs::nearest_point
// and engine/src/cmd/surface_tspline.rs::{tspline_feature,move_points} with
// doc/src/assembly.rs::{mat_inverse,apply_point} and doc/src/tspline_surface.rs::moved.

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
        return NearestVisibleControl(_points, pick, GetFrameVertices());
    }

    /// <summary>Finds the first visible control nearest a world pick after mapping it into the component.</summary>
    /// <param name="pick">World position to match.</param>
    /// <param name="placement">Rigid map from this local cage into its owning component.</param>
    /// <param name="componentToWorld">The owning occurrence's affine map to world space. Defaults to identity.</param>
    /// <returns>The local control index, or null if every distance is nonfinite.</returns>
    /// <remarks>Distances are measured in the component against the placed Cartesian controls.
    /// A placed coordinate may exceed the limit on local editable positions.</remarks>
    /// <exception cref="ArgumentException">The feature or occurrence frame is invalid.</exception>
    /// <exception cref="NotSupportedException">The local surface exceeds the editing limits.</exception>
    public int? GetNearestControlPointIndex(Point3d pick, Transform3d placement, Transform3d componentToWorld = default)
    {
        var toFrame = InvertComponent(componentToWorld);
        var controls = PlacedControlsForPicking(placement);
        return NearestVisibleControl(controls, InComponent(toFrame, pick), GetFrameVertices());
    }

    /// <summary>Offsets each distinct visible control picked by position, including its share of the hidden frame.</summary>
    /// <param name="picks">One through 16,384 model points in the coordinates of the cage.</param>
    /// <param name="offset">The same finite displacement for every picked control.</param>
    /// <returns>A new cage with the same mesh and weights.</returns>
    /// <remarks>All picks resolve against the original control positions before the first control moves.</remarks>
    /// <exception cref="ArgumentException">The count, offset or a pick is invalid, or two picks hit the same control.</exception>
    /// <exception cref="NotSupportedException">The source or edited net exceeds the local editing limits.</exception>
    public TSplineSurface3d MovePickedControlPoints(ReadOnlySpan<Point3d> picks, Vector3d offset)
        => MovePickedControlPoints(picks, offset, default);

    /// <summary>Displaces distinct controls picked in world space and returns an edited local cage.</summary>
    /// <param name="picks">One through 16,384 world positions picking visible controls.</param>
    /// <param name="offset">One world displacement for all picks, independent of the two origins.</param>
    /// <param name="placement">Rigid map from this local cage into its component.</param>
    /// <param name="componentToWorld">Map from component coordinates to world coordinates. Defaults to identity.</param>
    /// <returns>A local cage with the same mesh and weights. Reapply the placement when building the sheet.</returns>
    /// <remarks>Use the original local net. Both frames map forward. The occurrence is inverted once,
    /// then the displacement is resolved on the supplied feature axes before sharing it with the frame.</remarks>
    /// <exception cref="ArgumentException">A frame, count, displacement or pick is invalid, or two picks coincide on one control.</exception>
    /// <exception cref="NotSupportedException">The original or edited local net exceeds the authoring limits.</exception>
    public TSplineSurface3d MovePickedControlPoints(ReadOnlySpan<Point3d> picks, Vector3d offset, Transform3d placement,
        Transform3d componentToWorld = default)
    {
        if (!offset.IsFinite)
            throw new ArgumentException("The displacement must be finite.", nameof(offset));
        return MoveControlPoints(ResolveControlPicks(picks, offset, default, placement, componentToWorld));
    }

    /// <summary>Moves the nearest visible controls to their respective target positions.</summary>
    /// <param name="picks">One through 16,384 positions picking distinct controls of the original cage.</param>
    /// <param name="targets">One position per pick in the same coordinates, in pick order.</param>
    /// <returns>A new cage with offsets computed from the picked controls and shared with their frame vertices.</returns>
    /// <exception cref="ArgumentException">Counts differ, an input is invalid or two picks hit the same control.</exception>
    /// <exception cref="NotSupportedException">The source or edited net exceeds the local editing limits.</exception>
    public TSplineSurface3d MovePickedControlPointsTo(ReadOnlySpan<Point3d> picks, ReadOnlySpan<Point3d> targets)
        => MovePickedControlPointsTo(picks, targets, default);

    /// <summary>Moves visible controls selected in world coordinates to the requested world targets.</summary>
    /// <param name="picks">One through 16,384 world points identifying distinct controls on the unedited cage.</param>
    /// <param name="targets">One world position per pick, in pick order.</param>
    /// <param name="placement">Rigid map from local cage coordinates into the component.</param>
    /// <param name="componentToWorld">Map from the component into world coordinates. Defaults to identity.</param>
    /// <returns>A new local cage with the control displacements and their hidden frame shares.</returns>
    /// <remarks>The offset is measured from the actual placed control in component coordinates.
    /// The same placement and occurrence can be used on the returned local net.</remarks>
    /// <exception cref="ArgumentException">A frame, count, pick or target is invalid, or two picks reach one control.</exception>
    /// <exception cref="NotSupportedException">The original or edited local net exceeds the authoring limits.</exception>
    public TSplineSurface3d MovePickedControlPointsTo(ReadOnlySpan<Point3d> picks, ReadOnlySpan<Point3d> targets,
        Transform3d placement, Transform3d componentToWorld = default)
    {
        if (targets.Length != picks.Length)
            throw new ArgumentException("Each pick needs its own target.", nameof(targets));
        return MoveControlPoints(ResolveControlPicks(picks, default, targets, placement, componentToWorld));
    }

    private TSplineControlShift[] ResolveControlPicks(ReadOnlySpan<Point3d> picks, Vector3d offset,
        ReadOnlySpan<Point3d> targets, Transform3d placement, Transform3d componentToWorld)
    {
        var toFrame = InvertComponent(componentToWorld);
        if (picks.Length is < 1 or > MaximumAuthoredPoints)
            throw new ArgumentException("Pick one through 16,384 controls in a single move.", nameof(picks));
        var placed = PlacedControlsForPicking(placement);
        var hidden = GetFrameVertices();
        var selected = new bool[hidden.Length];
        var moves = new TSplineControlShift[picks.Length];
        for (var i = 0; i < picks.Length; i++)
        {
            var pick = InComponent(toFrame, picks[i]);
            if (NearestVisibleControl(placed, pick, hidden) is not { } vertex)
                throw new ArgumentException("No visible control is at a finite distance from this pick.", nameof(picks));
            if (selected[vertex])
                throw new ArgumentException($"Two picks reach control {vertex}. Pick each control only once.", nameof(picks));
            selected[vertex] = true;
            moves[i] = new(vertex, default);
        }

        // Resolve every ID before taking offsets. A target is a point, so
        // subtract the saved placed control after the occurrence inverse.
        // A common displacement passes through just the linear part.
        var by = toFrame.Transform(offset);
        for (var i = 0; i < moves.Length; i++)
        {
            var vertex = moves[i].Vertex;
            var shift = targets.IsEmpty ? by : InComponent(toFrame, targets[i]).OffsetFrom(placed[vertex]);
            // The feature is a checked rigid frame. The document computes
            // three dots even for accepted, slightly rounded directions.
            var local = new Vector3d(shift.Dot(placement.XAxis), shift.Dot(placement.YAxis), shift.Dot(placement.ZAxis));
            if (!local.IsFinite)
                throw new ArgumentException("Each move needs a finite local displacement.",
                    targets.IsEmpty ? nameof(offset) : nameof(targets));
            moves[i] = new(vertex, local);
        }
        return moves;
    }

    private Point3d[] PlacedControlsForPicking(Transform3d placement)
    {
        RequireFeaturePlacement(placement);
        RequireEditableCage();
        if (placement == default)
            return _points;

        // Definition::placed_points reads the Cartesian positions. Multiplying
        // by each weight and projecting again could move a nearest-point tie.
        var placed = new Point3d[_points.Length];
        for (var i = 0; i < placed.Length; i++)
            placed[i] = placement.Transform(_points[i]);
        return placed;
    }

    // Assembly::mat_inverse uses an affine determinant cutoff and computes
    // its own translation. Keep its addition order in both point transforms.
    private static Transform3d InvertComponent(Transform3d componentToWorld)
    {
        if (componentToWorld == default)
            return default;
        Span<double> matrix = stackalloc double[16];
        componentToWorld.CopyRowVectorMatrixTo(matrix);
        var x = componentToWorld.XAxis;
        var y = componentToWorld.YAxis;
        var z = componentToWorld.ZAxis;
        var determinant = x.Dot(y.Cross(z));
        if (!(Math.Abs(determinant) >= 1e-14 && double.IsFinite(determinant) && componentToWorld.Origin.IsFinite &&
            Math.Abs(matrix[3]) < 1e-9 && Math.Abs(matrix[7]) < 1e-9 && Math.Abs(matrix[11]) < 1e-9 &&
            Math.Abs(matrix[15] - 1) < 1e-9))
            throw new ArgumentException("The component needs a finite invertible affine map.", nameof(componentToWorld));

        var a = y.Cross(z).Divide(determinant);
        var b = z.Cross(x).Divide(determinant);
        var c = x.Cross(y).Divide(determinant);
        var origin = componentToWorld.Origin.OffsetFrom(default);
        return new(new(-a.Dot(origin), -b.Dot(origin), -c.Dot(origin)),
            new(a.X, b.X, c.X), new(a.Y, b.Y, c.Y), new(a.Z, b.Z, c.Z));
    }

    private static Point3d InComponent(Transform3d toFrame, Point3d world) =>
        toFrame.Transform(world.OffsetFrom(default)).Add(toFrame.Origin.OffsetFrom(default)).AsPoint();

    private static int? NearestVisibleControl(Point3d[] positions, Point3d pick, bool[] hidden)
    {
        var best = double.PositiveInfinity;
        int? chosen = null;
        for (var k = 0; k < positions.Length; k++)
        {
            if (hidden[k])
                continue;
            // Vec3Geom::dist compares the rounded square roots. Squared
            // distances can distinguish a pair that ties after projection.
            var distance = Math.Sqrt(positions[k].OffsetFrom(pick).LengthSquared);
            if (distance < best)
            {
                best = distance;
                chosen = k;
            }
        }
        return chosen;
    }
}
