// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts kernel-solidcore/src/surface_extend.rs::law_strip, sewn_to and law.

namespace TedToolkit.Geometry;

/// <summary>A single translated strip sewn to the edge from which it was generated.</summary>
/// <param name="Body">The resulting oriented open sheet.</param>
/// <param name="KeptFace">The original face in the result.</param>
/// <param name="GeneratedFace">The new strip made from the selected edge.</param>
/// <param name="Seam">The selected edge, now shared by the two faces at the same ID.</param>
public sealed record BrepSheetStripExtension(Brep Body, BrepFaceId KeptFace, BrepFaceId GeneratedFace, BrepEdgeId Seam);

public sealed partial class Brep
{
    /// <summary>Extends a free edge of a rectangular spline sheet by a translated strip.</summary>
    /// <param name="edge">One complete outer side of the sheet.</param>
    /// <param name="distance">A positive ruling length below one million model units.</param>
    /// <param name="radians">Signed tilt from the outward tangent toward the primary face normal, up to a right angle.</param>
    /// <param name="cancellationToken">Cancels the operation before construction or during validation.</param>
    /// <returns>The sewn sheet and the retained face, generated strip and common edge.</returns>
    /// <remarks>The sheet must have a single authored clamped spline chart, four distinct corners
    /// and four free edges. The rulings must admit one translation at the model scale.
    /// The original face and the strip retain independent UV charts.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge, distance or angle is invalid.</exception>
    /// <exception cref="NotSupportedException">The selection needs another strip construction or cannot sew at the picked edge alone.</exception>
    /// <exception cref="ArithmeticException">The strip cannot be evaluated or its far edge folds.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepSheetStripExtension ExtendSheetByTranslatedStrip(BrepEdgeId edge, double distance, double radians,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        RequireEdgeForQuery(edge);
        if (!IsOrientedSheet || !IsLaminaEdge(edge) || _edges.Length != 4 || _vertices.Length != 4 || Tolerance <= 0)
            throw new NotSupportedException("The strip requires a free side on an open rectangular sheet with positive tolerance.");

        var (surface, sides) = ReadSplineSheetSides();
        if (surface.KnotsU[0] != surface.DomainU.Start || surface.KnotsU[^1] != surface.DomainU.End ||
            surface.KnotsV[0] != surface.DomainV.Start || surface.KnotsV[^1] != surface.DomainV.End)
            throw new NotSupportedException("Both spline directions must be clamped.");
        var side = sides.Single(s => s.Trim.Edge == edge);
        var bounds = Bounds3d.Empty;
        foreach (var vertex in _vertices)
            bounds = bounds.Include(vertex.Point);

        var reversed = _faces[0].FirstSideIsReversed;
        var strip = surface.CreateTranslatedExtensionStrip(side.Side, distance, reversed ? -radians : radians, bounds.Size.Length);
        // The strip's minimum-V trim advances in U. Give its primary side the
        // opposite traversal to the source trim, including a reversed source.
        var backward = side.FixedU ? side.TraversalStart.Y > side.TraversalEnd.Y :
            side.TraversalStart.X > side.TraversalEnd.X;
        var patch = BrepPrimitives.CreateSurfaceSheetCore(strip, null, null, Tolerance, backward == reversed, null, out var ids);
        if (ids[0] is not { } baseEdge || patch.Edges.Length != 4 || patch.Vertices.Length != 4)
            throw new NotSupportedException("The strip must have a separate far edge and two free ends.");

        cancellationToken.ThrowIfCancellationRequested();
        var body = BrepStitcher.ClosePreparedOpening(this, patch, Tolerance, out var origins).Body;
        // The prepared stitch keeps source attributes and records concatenated edge IDs.
        // An extra join elsewhere or a missed base would change the strip's history.
        if (body.Faces.Length != 2 || body.Edges.Length != 7 || body.Vertices.Length != 6 ||
            origins[edge.Index] is not [var kept, var added] || kept != edge.Index || added != _edges.Length + baseEdge.Index ||
            !body.IsOrientedSheet || body.GetRadialEdgeUses(edge).Length != 2 ||
            body.CheckTopology(cancellationToken).Length != 0 ||
            !body.TryBoundEdgeTrimGap(edge, Tolerance, out _, cancellationToken))
            throw new NotSupportedException("The strip did not sew to exactly the selected edge within tolerance.");
        return new(body, new(0), new(1), edge);
    }
}
