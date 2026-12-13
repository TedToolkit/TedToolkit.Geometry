using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundSweptBossRootSelection(
        BrepRecord body, ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken cancellationToken)
    {
        if (rounds.Length != 4 || body.Faces.IsDefault || body.Vertices.IsDefault ||
            (body.Faces.Length, body.Edges.Length, body.Vertices.Length) != (11, 24, 16))
            return null;

        cancellationToken.ThrowIfCancellationRequested();
        var source = BrepConverter.ToKernel(body, validateTopology: true);
        if (!source.TryRoundSweptRectangularBossRoot(rounds, 1e-8, cancellationToken, out var rounded, out var made))
            return null;

        var record = BrepConverter.ToRecordWithRadialUses(rounded);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var reimported = BrepConverter.ToKernel(record, validateTopology: true);
        return reimported.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid
            ? (record, [.. made]) : null;
    }
}
