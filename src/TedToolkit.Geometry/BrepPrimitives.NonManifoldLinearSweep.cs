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
    /// vertex can add a wire edge to the exterior shell. This operation preserves overlapping regions.
    /// An exterior planar face of a solid refuses inward travel beyond the source tolerance. An explicitly selected edge
    /// between two such faces requires an outward component above the source tolerance through at least one plane.</remarks>
    /// <exception cref="ArgumentNullException">The source or selection is null.</exception>
    /// <exception cref="ArgumentException">The selection or direction is invalid, a selected planar face or edge sweeps onto its body, or the sweep geometry is degenerate.</exception>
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
    /// contribution has only rails, its contacts are imprinted and independent rails stay outside the result.
    /// An exterior planar face of a solid refuses inward travel beyond the source tolerance. An explicitly selected edge
    /// between two such faces requires an outward component above the source tolerance through at least one plane.</remarks>
    /// <exception cref="ArgumentException">The selection or direction is invalid, the travel collapses, or a selected planar face or edge sweeps onto its body.</exception>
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

        var displacement = unit.Scale(distance);
        CheckSelectedPlanarSweep(selection, displacement, nameof(distance), cancellationToken);
        return new SelectedTopologySweep(source, displacement, tolerance).Build(selection, join, cancellationToken);
    }

    private static void CheckSelectedPlanarSweep(BrepSweepSelection selection, Vector3d displacement, string distanceParameter,
        CancellationToken cancellationToken)
    {
        if (selection.Faces.IsEmpty && selection.Edges.IsEmpty)
            return;

        var source = selection.Source;
        var present = new byte[source.Faces.Length];
        var exterior = new byte[source.Faces.Length];
        foreach (var shell in source.Shells)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var outside = source.GetRegion(shell.Region).IsExterior;
            foreach (var use in shell.Faces)
            {
                var side = use.IsReversed ? (byte)2 : (byte)1;
                present[use.Face.Index] |= side;
                if (outside)
                    exterior[use.Face.Index] = exterior[use.Face.Index] == 0 ? side : (byte)3;
            }
        }

        foreach (var id in selection.Faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (TryReadOutwardComponent(id, out var along) && along.High < -source.Tolerance)
                throw new ArgumentException(FormattableString.Invariant(
                    $"Selected planar face {id.Index} sweeps into its body by {-along.High:R}, beyond the source tolerance {source.Tolerance:R}."),
                    distanceParameter);
        }

        foreach (var id in selection.Edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var uses = source.GetRadialEdgeUses(id);
            if (uses.IsEmpty)
                continue;
            var first = uses[0].Face;
            BrepFaceId? second = null;
            // A repeated trim of one face still represents only one supporting face.
            foreach (var use in uses[1..])
            {
                if (use.Face == first || use.Face == second)
                    continue;
                if (second.HasValue)
                {
                    second = null;
                    break;
                }
                second = use.Face;
            }
            if (second is not { } other || !TryReadOutwardComponent(first, out var firstAlong) ||
                !TryReadOutwardComponent(other, out var secondAlong))
                continue;
            var outward = Math.Max(firstAlong.High, secondAlong.High);
            if (outward <= source.Tolerance)
                throw new ArgumentException(FormattableString.Invariant(
                    $"Selected planar edge {id.Index} sweeps onto its body. Its maximum outward component {outward:R} is within the source tolerance {source.Tolerance:R}."),
                    distanceParameter);
        }

        bool TryReadOutwardComponent(BrepFaceId id, out RoundedInterval along)
        {
            along = default;
            // A sheet bounds the exterior on both sides. An internal face bounds it on neither side.
            var outer = exterior[id.Index];
            if (present[id.Index] != 3 || outer is not (1 or 2) || source.GetFace(id).Plane is not { } plane ||
                !plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var normal))
                return false;
            if (outer == 2)
                normal = normal.Scale(-1);
            along = MultiplyComponent(normal.X, displacement.X).TightAdd(MultiplyComponent(normal.Y, displacement.Y))
                .TightAdd(MultiplyComponent(normal.Z, displacement.Z));
            return true;
        }

        static RoundedInterval MultiplyComponent(double axis, double displacement) => axis == -1
            ? (RoundedInterval)(-displacement) : ((RoundedInterval)axis).TightMultiply(displacement);
    }
}
