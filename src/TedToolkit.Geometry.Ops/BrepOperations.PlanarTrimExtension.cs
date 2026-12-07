using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>An extended planar sheet as a portable B-rep with edge provenance.</summary>
/// <param name="Body">The new sheet record.</param>
/// <param name="Face">The extended face in the output record.</param>
/// <param name="Edges">The mapping from source record edges to their continuations.</param>
/// <param name="AddedEdges">The output edges added at curved neighbors.</param>
public sealed record BrepPlanarTrimExtensionRecord(BrepRecord Body, BrepFaceId Face,
    ImmutableArray<BrepTrimEdgeContinuation> Edges, ImmutableArray<BrepEdgeId> AddedEdges);

public static partial class BrepOperations
{
    /// <summary>Extends one planar face from an outer edge and returns a portable isolated sheet.</summary>
    /// <param name="record">The source body.</param>
    /// <param name="face">The planar face in the record.</param>
    /// <param name="edge">An outer edge of the face.</param>
    /// <param name="distance">The finite positive displacement in model units.</param>
    /// <param name="cancellationToken">Cancels construction and validation.</param>
    /// <inheritdoc cref="Brep.ExtendPlanarTrim" path="/exception"/>
    public static BrepPlanarTrimExtensionRecord ExtendPlanarTrim(BrepRecord record, BrepFaceId face, BrepEdgeId edge,
        double distance, CancellationToken cancellationToken = default) =>
        WritePlanarTrimExtension(BrepConverter.ToKernel(record).ExtendPlanarTrim(face, edge, distance, cancellationToken));

    /// <summary>Extends a straight outer edge until one new corner meets a point.</summary>
    /// <param name="record">The source body.</param>
    /// <param name="face">The planar face in the record.</param>
    /// <param name="edge">A straight outer edge of the face.</param>
    /// <param name="through">The spatial point that a corner of the displaced edge must meet.</param>
    /// <param name="cancellationToken">Cancels construction and validation.</param>
    /// <inheritdoc cref="Brep.ExtendPlanarTrimThrough" path="/exception"/>
    public static BrepPlanarTrimExtensionRecord ExtendPlanarTrimThrough(BrepRecord record, BrepFaceId face, BrepEdgeId edge,
        Point3d through, CancellationToken cancellationToken = default) =>
        WritePlanarTrimExtension(BrepConverter.ToKernel(record).ExtendPlanarTrimThrough(face, edge, through, cancellationToken));

    private static BrepPlanarTrimExtensionRecord WritePlanarTrimExtension(BrepPlanarTrimExtension result) =>
        new(BrepConverter.ToRecordWithRadialUses(result.Body), result.Face, result.Edges, result.AddedEdges);
}
