// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the selected-entity route of SmTopologySweep::DoSweep and SmTranslationalSweepGeometry, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Translates selected faces, edges, and vertices into higher-dimensional topology.</summary>
    /// <param name="source">The snapshot that owns the selection.</param>
    /// <param name="selection">The faces, edges, and vertices to sweep.</param>
    /// <param name="direction">A finite nonzero direction. Only its orientation is used.</param>
    /// <param name="distance">The signed travel along the unit direction.</param>
    /// <param name="stitch">Join the swept pieces along their corresponding edges and vertices. False keeps independent sheets and wires.</param>
    /// <param name="tolerance">The positive model-space distance used for sweep validation and trim correspondence.</param>
    /// <returns>A snapshot containing the source geometry and the generated topological entities.</returns>
    /// <remarks>Faces take precedence over their boundary edges, and edges take precedence over their endpoints.
    /// A stitched face remains as a shared interface between regions. An edge can add a two-sided sheet and a
    /// vertex can add a wire edge to the exterior shell. This operation preserves overlapping regions.</remarks>
    /// <exception cref="ArgumentNullException">The source or selection is null.</exception>
    /// <exception cref="ArgumentException">The selection belongs to another snapshot, the direction is invalid, or the sweep geometry is degenerate.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The swept geometry or its incidence cannot be represented.</exception>
    public static Brep CreateNonManifoldLinearSweep(Brep source, BrepSweepSelection selection, Vector3d direction,
        double distance, bool stitch = true, double tolerance = 1e-5) =>
        CreateNonManifoldLinearSweep(source, selection, direction, distance,
            stitch ? BrepSweepJoin.Stitch : BrepSweepJoin.Separate, tolerance);

    /// <summary>Translates selected topology using the specified join mode.</summary>
    /// <param name="source">The snapshot that owns the selection.</param>
    /// <param name="selection">The faces, edges, and vertices to sweep.</param>
    /// <param name="direction">A finite nonzero direction. Only its orientation is used.</param>
    /// <param name="distance">The signed travel along the unit direction.</param>
    /// <param name="join">How the generated topology is joined to the source.</param>
    /// <param name="tolerance">The positive model-space sewing and contact tolerance.</param>
    /// <param name="cancellationToken">Cancels sweep construction or imprints.</param>
    /// <returns>The source and the generated topology in one immutable snapshot.</returns>
    /// <remarks>Piecewise assembly retains source material and the generated interfaces. When the
    /// contribution has only rails, its contacts are imprinted and independent rails stay outside the result.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The distance, join mode, or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static Brep CreateNonManifoldLinearSweep(Brep source, BrepSweepSelection selection, Vector3d direction,
        double distance, BrepSweepJoin join, double tolerance = 1e-5, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(source);
        ArgumentNullException.ThrowIfNull(selection);
        if (!ReferenceEquals(source, selection.Source))
            throw new ArgumentException("The sweep selection belongs to a different B-rep snapshot.", nameof(selection));
        if (!direction.TryNormalizeDirection(out var unit))
            throw new ArgumentException("A finite nonzero sweep direction is required.", nameof(direction));
        if (!double.IsFinite(distance))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (!(tolerance > 0 && double.IsFinite(tolerance * 2)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (!Enum.IsDefined(join))
            throw new ArgumentOutOfRangeException(nameof(join));
        cancellationToken.ThrowIfCancellationRequested();
        if (selection.Faces.IsEmpty && selection.Edges.IsEmpty && selection.Vertices.IsEmpty)
            return source;
        if (Math.Abs(distance) < 2 * tolerance ||
            (Math.Abs(distance) == 2 * tolerance && (!selection.Faces.IsEmpty || !selection.Edges.IsEmpty)))
            throw new ArgumentException("The sweep distance collapses at the selected tolerance.", nameof(distance));

        return new SelectedTopologySweep(source, unit.Scale(distance), tolerance).Build(selection, join, cancellationToken);
    }
}
