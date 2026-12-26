// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/surface_cvs/field.rs::field_of_moves and field_face.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Records an edit on the editable spline net of one face.</summary>
    /// <param name="face">The face in this body.</param>
    /// <param name="moves">Control indices and Cartesian displacements. Repeated indices accumulate in order.</param>
    /// <param name="locks">Control rows to hold on each side of the editable chart.</param>
    /// <returns>The field with normalized knot vectors, ready to replay after an upstream edit.</returns>
    /// <remarks>Use <see cref="GetFaceControlSurface"/> for the net and axis order. The editable form
    /// includes an exact analytic spline chart or the Coons patch of an eligible planar outline.</remarks>
    /// <exception cref="ArgumentException">A move, index or lock is invalid, or a selected point is held.</exception>
    /// <exception cref="NotSupportedException">The face cannot supply an editable sheet.</exception>
    public SplineOffsetField CreateFaceOffsetField(BrepFaceId face, ReadOnlySpan<SurfaceControlPointOffset> moves,
        SurfaceOffsetLocks locks = default) => GetFaceControlSurface(face).CreateOffsetField(moves, locks);

    /// <summary>Replays a displacement field on a face, carrying the changed sides into neighboring faces.</summary>
    /// <param name="face">The face in this body whose support receives the field.</param>
    /// <param name="field">The displacement field in normalized support parameters.</param>
    /// <returns>A new body with the edited face on a spline, preserving its face ID and first-side orientation.</returns>
    /// <remarks>Unchanged boundaries keep their spatial edges. A moving boundary requires a result
    /// with the original grid dimensions. Matching spline neighbors follow at their seam controls,
    /// and planar neighbors can follow edges that stay in their planes. A previously certified outward
    /// closed solid must pass the outward-solid check after the edit.</remarks>
    /// <exception cref="ArgumentNullException">The field is null.</exception>
    /// <exception cref="ArgumentException">The face ID or field is invalid for this support.</exception>
    /// <exception cref="NotSupportedException">The chart, a moved boundary or a neighbor is unsupported.</exception>
    /// <exception cref="BrepControlSeamMismatchException">A changed side reaches an incompatible shared control row.</exception>
    /// <exception cref="ArithmeticException">The changed geometry cannot be represented or joined.</exception>
    /// <exception cref="InvalidOperationException">The replacement loses the input solid's outward certificate.</exception>
    public Brep WithFaceOffsetField(BrepFaceId face, SplineOffsetField field)
    {
        ArgumentNullException.ThrowIfNull(field);
        var net = ReadSelectedControlFace(face);
        var original = net.Surface;
        var edited = field.Apply(original);
        var changed = original.GetMovedSides(edited);
        var picks = new List<SurfaceControlPointIndex>();
        if (changed != SurfaceBoundarySides.None)
        {
            if (original.ControlPointCountU != edited.ControlPointCountU || original.ControlPointCountV != edited.ControlPointCountV)
                throw new NotSupportedException("A field cannot move a face boundary after its control grid changed size.");

            // A changed side seeds its entire row, corners included. A neighboring seam
            // can then transfer additional indices back to the selected face.
            for (var i = 0; i < edited.ControlPointCountU; i++)
                for (var j = 0; j < edited.ControlPointCountV; j++)
                    if (i == 0 && changed.HasFlag(SurfaceBoundarySides.MinimumU) ||
                        i == edited.ControlPointCountU - 1 && changed.HasFlag(SurfaceBoundarySides.MaximumU) ||
                        j == 0 && changed.HasFlag(SurfaceBoundarySides.MinimumV) ||
                        j == edited.ControlPointCountV - 1 && changed.HasFlag(SurfaceBoundarySides.MaximumV))
                        picks.Add(new(i, j));
        }

        // surface_cvs.rs::follow_and_splice always replaces the picked support.
        // An interior edit has no seam seeds and can legitimately change both counts.
        var inputs = ReadControlFaces();
        inputs[face.Index] = net;
        var moves = FollowControlMoves(face, edited, picks, inputs);
        moves.TryAdd(face.Index, []);
        var rebuilt = RebuildControlFaces(face, edited, inputs, moves, null);
        if (IsManifoldSolid && CheckOutwardSolid().IsOutward)
        {
            var verdict = rebuilt.CheckOutwardSolid();
            if (!verdict.IsOutward)
                throw new InvalidOperationException($"The face offset failed the outward solid check ({verdict.Status}).");
        }
        return rebuilt;
    }
}
