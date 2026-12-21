using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Exact planar pieces of selected portable edges.</summary>
/// <param name="Tolerance">The body-scale reading allowance, if it is available.</param>
/// <param name="Pieces">One result per edge in requested order. An unreadable edge has a null entry.</param>
public sealed record PlanarEdgeReadback(double? Tolerance, ImmutableArray<PlanarCurvePieceRecord?> Pieces);

public static partial class BrepOperations
{
    /// <summary>Gets the model-space allowance used to read planar edges of a portable body.</summary>
    /// <param name="body">The portable boundary representation.</param>
    /// <param name="cancellationToken">Cancels the body scan.</param>
    /// <inheritdoc cref="Brep.GetPlanarEdgesTolerance" path="/returns|/remarks|/exception"/>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    public static double GetPlanarEdgesTolerance(BrepRecord body, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        cancellationToken.ThrowIfCancellationRequested();
        return BrepConverter.ToKernel(body).GetPlanarEdgesTolerance(cancellationToken);
    }

    /// <summary>Reads portable edges in a plane, retaining their analytic support or exact spline interval.</summary>
    /// <param name="body">The portable boundary representation.</param>
    /// <param name="edges">Edge IDs in requested result order.</param>
    /// <param name="frame">The portable target frame.</param>
    /// <param name="cancellationToken">Cancels the edge scan.</param>
    /// <returns>The reading tolerance and a slot per requested edge.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A requested edge ID is outside the portable body.</exception>
    /// <inheritdoc cref="Brep.ReadPlanarEdges" path="/exception"/>
    public static PlanarEdgeReadback ReadPlanarEdges(BrepRecord body, ReadOnlySpan<BrepEdgeId> edges, FrameRecord frame,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        cancellationToken.ThrowIfCancellationRequested();
        foreach (var id in edges)
            if ((uint)id.Index >= (uint)body.Edges.Length)
                throw new ArgumentOutOfRangeException(nameof(edges), "A selected edge is outside the portable body.");
        var read = BrepConverter.ToKernel(body).ReadPlanarEdges(edges, FrameConverter.ToKernel(frame), cancellationToken);
        return new(read.Tolerance, [.. read.Pieces.Select(piece => piece is null ? null : PlanarProfileConverter.ToRecord(piece))]);
    }
}

public static partial class CurveOperations
{
    /// <inheritdoc cref="PlanarSplineOperations.ReadPlanarPiece"/>
    public static PlanarCurvePieceRecord? ReadPlanarPiece(CurveRecord source, ParameterInterval interval, Frame3d target,
        BoundedCurveProjectionOptions options = default, (Point3d Start, Point3d End)? expectedEndpoints = null)
    {
        var read = CurveConverter.ToKernel(source).ReadPlanarPiece(interval, target, options, expectedEndpoints);
        return read is null ? null : PlanarProfileConverter.ToRecord(read);
    }
}
