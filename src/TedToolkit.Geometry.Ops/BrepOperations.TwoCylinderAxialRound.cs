using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundTwoCylinderAxialSelection(
        BrepRecord body, ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken cancellationToken)
    {
        if (rounds.Length != 1 || body.Faces.IsDefault || body.Vertices.IsDefault ||
            (body.Faces.Length, body.Edges.Length, body.Vertices.Length) != (4, 6, 4) ||
            body.Faces.Count(face => face is { SurfaceLabel: CylinderSurfaceRecord }) != 2 ||
            body.Faces.Count(face => face is { Plane: not null }) != 2)
            return null;

        cancellationToken.ThrowIfCancellationRequested();
        var stock = BrepConverter.ToKernel(body, validateTopology: true);
        if (!ExactRoundBuilder.TryRoundTwoCylinderAxialEdge(stock, rounds[0], 1e-8, cancellationToken, out var rounded, out var made))
            return null;
        var record = BrepConverter.ToRecordWithRadialUses(rounded);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return (record, [made]);
    }
}
