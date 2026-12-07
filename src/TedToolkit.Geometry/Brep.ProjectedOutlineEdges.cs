using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The planar pieces and spatial source interval of a projected B-rep edge.</summary>
/// <param name="Source">The source edge interval in its intrinsic parameterization.</param>
/// <param name="Pieces">The projected pieces after outline normalization.</param>
public sealed record BrepProjectedOutlineEdge(BrepOutlineStretch Source, ImmutableArray<PlanarCurvePiece> Pieces);

public sealed partial class Brep
{
    /// <summary>Projects directional edge outlines into the supplied frame's XY plane.</summary>
    /// <param name="frame">The orthonormal projection frame whose Z axis points toward the observer.</param>
    /// <param name="modelSize">A positive finite model size used by the edge outline query.</param>
    /// <param name="cancellationToken">Cancels classification and bounded curve projection.</param>
    /// <returns>One group of normalized planar pieces per nondegenerate source interval.</returns>
    /// <remarks>Only the retained intervals of the original edges are projected. Each group preserves its edge ID and
    /// parameter range. Edge visibility is classified locally by incident face facing.</remarks>
    /// <exception cref="ArgumentException">The target projection frame is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The model size is invalid.</exception>
    /// <exception cref="NotSupportedException">An incident face or retained edge interval could not be read or projected.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public ImmutableArray<BrepProjectedOutlineEdge> ProjectOutlineEdges(Frame3d frame, double modelSize,
        CancellationToken cancellationToken = default)
    {
        if (!frame.Origin.IsFinite || !frame.IsValid())
            throw new ArgumentException("The projection frame must be finite and orthonormal.", nameof(frame));
        var stretches = GetOutlineStretches(frame.ZAxis, modelSize, cancellationToken);
        var result = ImmutableArray.CreateBuilder<BrepProjectedOutlineEdge>();
        foreach (var stretch in stretches)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = GetEdge(stretch.Edge);
            var tolerance = Math.Max(Math.Max(Tolerance, edge.Tolerance), modelSize * 1e-6);
            var bounded = edge with { Interval = stretch.Interval, StartVertex = null, EndVertex = null };
            var piece = PlanarProfileEdgeReader.Project(bounded, frame, Tolerance, reversed: false, parallelOnly: false,
                (stretch.Start, stretch.End), tolerance)
                ?? throw new NotSupportedException($"Outline edge {stretch.Edge.Index} could not be projected.");
            if (piece is PlanarCurvePiece.Segment { Geometry: ProfileLine line } && line.Start == line.End)
                continue;
            var pieces = PlanarOutline.TidyStretch([piece]);
            if (!pieces.IsEmpty)
                result.Add(new(stretch, pieces));
        }
        return result.ToImmutable();
    }
}
