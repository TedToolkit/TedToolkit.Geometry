// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the cap and section classification in solidcore-ops/src/cap.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>The levels and tolerances of a prism before sectioning it at a target face.</summary>
/// <param name="Origin">The reference point for measuring cap levels.</param>
/// <param name="Direction">The unit prism direction.</param>
/// <param name="StartLevel">The near cap level along the direction from the reference point.</param>
/// <param name="FarLevel">The far cap level along the same direction.</param>
/// <param name="CapTolerance">The model-space level tolerance for recognizing either cap.</param>
/// <param name="SectionTolerance">The positive finite model-space tolerance for certifying the section edges.</param>
public readonly record struct PrismCutQuery(Point3d Origin, Vector3d Direction, double StartLevel, double FarLevel,
    double CapTolerance, double SectionTolerance);

/// <summary>How a prism fragment relates to the cut face.</summary>
public enum PrismCutPart
{
    /// <summary>The fragment lacks the prism's start cap.</summary>
    Dropped,

    /// <summary>The far cap survives or the supplied section does not certify that the fragment ends at the target face.</summary>
    ReachesPast,

    /// <summary>The fragment has the start cap and a certified section on the target face.</summary>
    Kept,
}

public static partial class BrepOperations
{
    /// <summary>Tests whether each selected edge of one body lies inside or on the boundary of a target face.</summary>
    /// <param name="target">The record containing the target face.</param>
    /// <param name="face">The face index in <paramref name="target"/>.</param>
    /// <param name="source">The record containing the edges.</param>
    /// <param name="edges">The edge indices in <paramref name="source"/>.</param>
    /// <param name="tolerance">The positive finite distance tolerance in model units.</param>
    /// <param name="cancellationToken">Cancels edge classification.</param>
    /// <returns>True if every selected edge's full trim interval lies on the target face. Empty selections return true.</returns>
    /// <exception cref="ArgumentNullException">A body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A face, edge, or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool AreEdgesOnFace(BrepRecord target, BrepFaceId face, BrepRecord source, ReadOnlySpan<BrepEdgeId> edges,
        double tolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(target);
        ArgumentNullException.ThrowIfNull(source);
        cancellationToken.ThrowIfCancellationRequested();
        var shared = BrepConverter.ToKernel(target);
        return shared.AreEdgesOnFace(face, ReferenceEquals(target, source) ? shared : BrepConverter.ToKernel(source),
            edges, tolerance, cancellationToken);
    }

    /// <summary>Tests whether each selected spatial edge lies on a target face and within its trims.</summary>
    /// <param name="target">The snapshot containing the target face.</param>
    /// <param name="face">The face ID in <paramref name="target"/>.</param>
    /// <param name="source">The snapshot containing the selected edges.</param>
    /// <param name="edges">The selected source edges.</param>
    /// <param name="tolerance">The positive finite distance tolerance in model units.</param>
    /// <param name="cancellationToken">Cancels edge classification.</param>
    /// <returns>True if every selected edge lies on the target face. Empty selections return true.</returns>
    /// <exception cref="ArgumentNullException">A body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A face, edge, or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool AreEdgesOnFace(this Brep target, BrepFaceId face, Brep source, ReadOnlySpan<BrepEdgeId> edges,
        double tolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(target);
        ArgumentNullException.ThrowIfNull(source);
        if ((uint)face.Index >= (uint)target.Faces.Length)
            throw new ArgumentOutOfRangeException(nameof(face));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        foreach (var id in edges)
            if ((uint)id.Index >= (uint)source.Edges.Length)
                throw new ArgumentOutOfRangeException(nameof(edges));
        cancellationToken.ThrowIfCancellationRequested();
        foreach (var id in edges)
        {
            var edge = source.GetEdge(id);
            if (!target.IsCurveOnFace(face, edge.Curve, edge.Interval, tolerance, cancellationToken))
                return false;
        }
        return true;
    }

    /// <summary>Classifies a cut prism fragment by its surviving caps and its section on a target face.</summary>
    /// <param name="target">The target body containing the cutting face.</param>
    /// <param name="face">The target face index.</param>
    /// <param name="part">The fragment containing the section edges.</param>
    /// <param name="planarFaces">The fragment's planar face planes.</param>
    /// <param name="section">The fragment edges introduced by the cut.</param>
    /// <param name="cut">The cap levels and tolerances of the original prism.</param>
    /// <param name="cancellationToken">Cancels cap and section checks.</param>
    /// <returns>The status of the fragment relative to the requested cut.</returns>
    /// <remarks>A fragment without the start cap is dropped. A fragment with the far cap or an empty
    /// section reaches past the target. Other fragments must certify their full section on the target.</remarks>
    /// <exception cref="ArgumentNullException">A body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A needed face, edge, or section tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static PrismCutPart ClassifyPrismCutPart(BrepRecord target, BrepFaceId face, BrepRecord part,
        ReadOnlySpan<Plane3d> planarFaces, ReadOnlySpan<BrepEdgeId> section, PrismCutQuery cut,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(target);
        ArgumentNullException.ThrowIfNull(part);
        cancellationToken.ThrowIfCancellationRequested();
        var hasStart = false;
        var hasFar = false;
        foreach (var plane in planarFaces)
        {
            hasStart |= plane.IsAtHeight(cut.Origin, cut.Direction, cut.StartLevel, cut.CapTolerance);
            hasFar |= plane.IsAtHeight(cut.Origin, cut.Direction, cut.FarLevel, cut.CapTolerance);
            if (hasStart && hasFar)
                break;
        }
        if (!hasStart)
            return PrismCutPart.Dropped;
        if (hasFar || section.IsEmpty ||
            !AreEdgesOnFace(target, face, part, section, cut.SectionTolerance, cancellationToken))
            return PrismCutPart.ReachesPast;
        return PrismCutPart.Kept;
    }
}
