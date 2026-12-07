using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The selected intrinsic edge intervals read in a planar coordinate frame.</summary>
/// <param name="Tolerance">The body-scale reading tolerance, or null when no edge vertices establish a scale.</param>
/// <param name="Pieces">One slot per selected edge, with null for an unreadable piece.</param>
public sealed record BrepPlanarEdges(double? Tolerance, ImmutableArray<PlanarCurvePiece?> Pieces);

public sealed partial class Brep
{
    /// <summary>Reads the selected spatial edges as exact planar curves, with analytic lines and circular arcs preferred.</summary>
    /// <param name="edges">Edge IDs in requested result order.</param>
    /// <param name="frame">The target coordinate frame.</param>
    /// <param name="cancellationToken">Cancels the edge scan.</param>
    /// <returns>The body-scale tolerance and one slot per ID, preserving intrinsic direction and repeated selections.</returns>
    /// <remarks>Edges on a nonparallel plane may produce an exact projected spline. Invalid IDs leave null slots.</remarks>
    /// <exception cref="ArgumentException">The target frame is invalid.</exception>
    /// <exception cref="OperationCanceledException">The edge scan was canceled.</exception>
    public BrepPlanarEdges ReadPlanarEdges(ReadOnlySpan<BrepEdgeId> edges, Frame3d frame, CancellationToken cancellationToken = default)
    {
        if (!frame.Origin.IsFinite || !frame.IsValid())
            throw new ArgumentException("The target frame must be finite and orthonormal.", nameof(frame));
        cancellationToken.ThrowIfCancellationRequested();
        var pieces = new PlanarCurvePiece?[edges.Length];
        if (GetEdgeVertexBoxSize() is not { } size)
            return new(null, ImmutableArray.CreateRange(pieces));
        var tolerance = 10 * Math.Max(1e-9, size * 1e-7);
        for (var i = 0; i < edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = edges[i];
            if ((uint)id.Index >= (uint)Edges.Length)
                continue;
            var edge = GetEdge(id);
            if (GetPrismEndpoints(edge) is { } endpoints)
                pieces[i] = PlanarProfileEdgeReader.Project(edge, frame, Tolerance, reversed: false, parallelOnly: false,
                    endpoints, tolerance);
        }
        return new(tolerance, ImmutableArray.CreateRange(pieces));
    }
}
