// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the supported fan boundary assembly in SolidCore's blend/fillet_corner/p1.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    /// <summary>Closes a prepared fillet opening with a supported corner fan.</summary>
    /// <param name="retained">The retained shell with only the selected opening.</param>
    /// <param name="opening">Five or more open edges directed head to tail along the rim.</param>
    /// <param name="solid">The resulting closed solid on success.</param>
    /// <param name="modelTolerance">The positive fitting and sewing tolerance.</param>
    /// <param name="tangencyToleranceRadians">The finite nonnegative tangent-field fitting tolerance.</param>
    /// <param name="cancellationToken">Cancels preparation, fitting, or sewing.</param>
    /// <returns>Whether the fan closes the retained shell into one manifold solid.</returns>
    /// <remarks>The retained edges and their UV trims are split at their parameter midpoints to match the
    /// fan's boundary halves. The sewn fan trims use their spatial edges' parameter intervals.
    /// Edge splitting and sewing produce new snapshots.</remarks>
    /// <exception cref="ArgumentNullException">The retained shell is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">The construction was canceled.</exception>
    public static bool TryClosePreparedNSidedCorner(Brep retained, ReadOnlySpan<PreparedCoonsCornerEdge> opening,
        [NotNullWhen(true)] out Brep? solid, double modelTolerance = 1e-6,
        double tangencyToleranceRadians = BSplineSurface.CoonsCornerResolution, CancellationToken cancellationToken = default)
    {
        ReadOnlyMemory<PreparedCoonsCornerEdge>[] openings = opening.Length < 5 ? [] : [opening.ToArray()];
        return TryClosePreparedCorners(retained, openings, out solid, modelTolerance, tangencyToleranceRadians,
            cancellationToken);
    }

    /// <summary>Closes prepared fillet openings together in one retained shell.</summary>
    /// <param name="retained">The retained shell with all selected openings.</param>
    /// <param name="openings">Each opening's open edges in head-to-tail order. For four edges, the first runs along
    /// increasing U at minimum V and the next runs along increasing V at maximum U.</param>
    /// <param name="solid">The resulting closed solid on success.</param>
    /// <param name="modelTolerance">The positive fitting and sewing tolerance.</param>
    /// <param name="tangencyToleranceRadians">The finite nonnegative tangent-field fitting tolerance.</param>
    /// <param name="cancellationToken">Cancels preparation, fitting, or sewing.</param>
    /// <returns>Whether every selected rim joins its own fill and the resulting body is one manifold solid.</returns>
    /// <remarks>Each rim must contain at least three edges. Three-edge rims use a Coons patch with a collapsed
    /// side, four-edge rims use a regular Coons patch, and larger rims use supported corner fans.
    /// Every open edge must belong to exactly one rim.
    /// A successful call publishes one new snapshot with every opening closed.</remarks>
    /// <exception cref="ArgumentNullException">The retained shell is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">The construction was canceled.</exception>
    public static bool TryClosePreparedCorners(Brep retained, ReadOnlySpan<ReadOnlyMemory<PreparedCoonsCornerEdge>> openings,
        [NotNullWhen(true)] out Brep? solid, double modelTolerance = 1e-6,
        double tangencyToleranceRadians = BSplineSurface.CoonsCornerResolution, CancellationToken cancellationToken = default) =>
        TryClosePreparedCornersCore(retained, openings, null, null, out solid, modelTolerance, tangencyToleranceRadians,
            cancellationToken);

    private static bool TryClosePreparedCornersCore(Brep retained, ReadOnlySpan<ReadOnlyMemory<PreparedCoonsCornerEdge>> openings,
        BrepVertexId? triangularApex, BrepBoundaryPoint? apexSupport, [NotNullWhen(true)] out Brep? solid, double modelTolerance,
        double tangencyToleranceRadians, CancellationToken cancellationToken)
    {
        ArgumentNullException.ThrowIfNull(retained);
        if (!(modelTolerance > 0 && double.IsFinite(modelTolerance)))
            throw new ArgumentOutOfRangeException(nameof(modelTolerance));
        if (!(tangencyToleranceRadians >= 0 && double.IsFinite(tangencyToleranceRadians)))
            throw new ArgumentOutOfRangeException(nameof(tangencyToleranceRadians));
        cancellationToken.ThrowIfCancellationRequested();
        solid = null;
        if (openings.IsEmpty)
            return false;

        var owners = new Dictionary<BrepEdgeId, int>();
        var splitEdges = new List<BrepEdgeId>();
        var rims = new CoonsCornerSide[openings.Length][];
        try
        {
            for (var i = 0; i < openings.Length; i++)
            {
                var opening = openings[i].Span;
                if (opening.Length < 3)
                    return false;
                var sides = new CoonsCornerSide[opening.Length];
                for (var j = 0; j < sides.Length; j++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var input = opening[j];
                    var edge = input.Edge;
                    if (!owners.TryAdd(edge, i))
                        return false;
                    if (sides.Length > 4)
                        splitEdges.Add(edge);
                    if (sides.Length == 4 && j >= 2)
                        input = input with { IsReversed = !input.IsReversed };
                    if (ReadPreparedCoonsSide(retained, input) is not { } side)
                        return false;
                    sides[j] = side;
                }
                if (sides.Length == 3)
                {
                    if (ArrangeTriangleRim(retained, opening, sides, triangularApex, apexSupport, modelTolerance) is not { } triangle)
                        return false;
                    sides = triangle;
                }
                rims[i] = sides;
            }
            for (var i = 0; i < retained.Edges.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                BrepEdgeId edge = new(i);
                if (retained.IsLaminaEdge(edge) && !owners.ContainsKey(edge))
                    return false;
            }

            var sources = new Brep[rims.Length + 1];
            var faceOffsets = new int[rims.Length + 1];
            faceOffsets[0] = retained.Faces.Length;
            for (var i = 0; i < rims.Length; i++)
            {
                var sides = rims[i];
                var fill = sides.Length == 4
                    ? BrepPrimitives.CreateCoonsCornerSheet(sides[0], sides[2], sides[3], sides[1],
                        modelTolerance, tangencyToleranceRadians, cancellationToken)
                    : BrepPrimitives.CreateNSidedCornerSheet(sides, modelTolerance,
                        tangencyToleranceRadians, cancellationToken).Sheet;
                sources[i + 1] = fill;
                faceOffsets[i + 1] = faceOffsets[i] + fill.Faces.Length;
            }
            var (split, pieces) = SplitPreparedFanRims(retained, splitEdges, modelTolerance, cancellationToken);
            sources[0] = split;
            cancellationToken.ThrowIfCancellationRequested();
            var sewn = BrepStitcher.ClosePreparedOpenings(sources, modelTolerance);
            cancellationToken.ThrowIfCancellationRequested();
            if (!sewn.ProducesSolid || sewn.StitchedEdgeCount != owners.Count + splitEdges.Count ||
                sewn.Body.Faces.Length != faceOffsets[^1] || sewn.Body.GetMaterialCensus() != (1, 0) ||
                sewn.Body.Edges.Length < split.Edges.Length)
                return false;
            foreach (var (edge, owner) in owners)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!IsJoinedToSelectedFill(edge, owner) ||
                    pieces.TryGetValue(edge, out var halves) && !IsJoinedToSelectedFill(halves[1], owner))
                    return false;
            }
            solid = sewn.Body.MatchSewnTrimIntervals(retained.Faces.Length, cancellationToken);
            return true;

            bool IsJoinedToSelectedFill(BrepEdgeId edge, int owner)
            {
                // Sewing keeps the first edge in each pair. Check the retained prefix and both incident faces.
                var original = split.GetEdge(edge);
                var joined = sewn.Body.GetEdge(edge);
                if (!ReferenceEquals(original.Curve, joined.Curve) || original.Interval != joined.Interval)
                    return false;
                var radial = sewn.Body.GetRadialEdgeUses(edge);
                if (radial.Length != 2)
                    return false;
                var first = Math.Min(radial[0].Face.Index, radial[1].Face.Index);
                var fill = Math.Max(radial[0].Face.Index, radial[1].Face.Index);
                return first < retained.Faces.Length && fill >= faceOffsets[owner] && fill < faceOffsets[owner + 1];
            }
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NSidedPatchToleranceException)
        {
            return false;
        }
    }

    private static (Brep Body, Dictionary<BrepEdgeId, BrepEdgeId[]> EdgePieces) SplitPreparedFanRims(
        Brep retained, List<BrepEdgeId> edges,
        double tolerance, CancellationToken cancellationToken)
    {
        if (edges.Count == 0)
            return (retained, []);
        var vertices = new List<BrepVertex>(retained.Vertices.ToArray());
        var cuts = new Dictionary<BrepEdgeId, List<(double Parameter, BrepVertexId Vertex)>>();
        foreach (var edge in edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var original = retained.GetEdge(edge);
            var midpoint = original.Interval.Evaluate(.5);
            if (!(original.Interval.Min < midpoint && midpoint < original.Interval.Max))
                throw new ArithmeticException("The opening edge has no representable midpoint.");
            var middle = new BrepVertexId(vertices.Count);
            vertices.Add(new(original.Curve.Evaluate(midpoint)));
            cuts.Add(edge, [(midpoint, middle)]);
        }
        return retained.ApplyBoundarySplits(vertices.ToArray(), cuts, cancellationToken, trimContactTolerance: tolerance);
    }
}
