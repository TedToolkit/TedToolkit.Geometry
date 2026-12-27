// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts kernel-solidcore/src/surface_extend.rs::law_strip, sewn_to and law.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Sews straight rulings of a fixed length and signed tilt to a free side of a spline sheet.</summary>
    /// <param name="edge">One complete natural edge of the source chart.</param>
    /// <param name="distance">A positive ruling length below one million model units.</param>
    /// <param name="radians">Tilt from the outward tangent toward the primary face normal, from −π/2 to π/2.</param>
    /// <param name="cancellationToken">Cancels construction, fitting or validation.</param>
    /// <returns>The sheet with a second face, both face IDs and the original edge ID shared at the seam.</returns>
    /// <remarks>The source must be one clamped spline sheet with four distinct corners and four free edges.
    /// The strip follows the increasing parameter of the selected side. Its ruling direction can vary
    /// along the side. Fitted far curves and folds use the station checks of <see cref="BSplineSurface.CreateExtensionStrip"/>.
    /// The entire sewn seam is checked against the original tolerance on the retained edge clock.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge, distance or angle is invalid.</exception>
    /// <exception cref="NotSupportedException">The chart, ruling field or seam cannot be constructed within the supported limits.</exception>
    /// <exception cref="ArithmeticException">A ruling cannot be evaluated, the fit fails or the far edge folds.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepSheetStripExtension ExtendSheetByLawStrip(BrepEdgeId edge, double distance, double radians,
        CancellationToken cancellationToken = default) =>
        ExtendSheetStripCore(edge, distance, radians, translatedOnly: false, cancellationToken);

    private BrepSheetStripExtension ExtendSheetStripCore(BrepEdgeId edge, double distance, double radians,
        bool translatedOnly, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var (surface, side, size) = ReadSheetStripInput(edge);
        var reversed = _faces[0].FirstSideIsReversed;
        var angle = reversed ? -radians : radians;
        var strip = translatedOnly
            ? surface.CreateTranslatedExtensionStrip(side.Side, distance, angle, size)
            : surface.CreateExtensionStrip(side.Side, distance, angle, size, cancellationToken);
        return SewSheetStrip(edge, side, strip, !translatedOnly, cancellationToken);
    }

    private (BSplineSurface Surface, SplineSheetSide Side, double Size) ReadSheetStripInput(BrepEdgeId edge)
    {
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
        return (surface, side, bounds.Size.Length);
    }

    private BrepSheetStripExtension SewSheetStrip(BrepEdgeId edge, SplineSheetSide side, BSplineSurface strip,
        bool usePiecewiseSplineProof, CancellationToken cancellationToken)
    {
        var reversed = _faces[0].FirstSideIsReversed;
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
            !body.TryBoundEdgeTrimGap(edge, Tolerance, out _, cancellationToken, usePiecewiseSplineProof))
            throw new NotSupportedException("The strip did not sew to exactly the selected edge within tolerance.");
        return new(body, new(0), new(1), edge);
    }
}
