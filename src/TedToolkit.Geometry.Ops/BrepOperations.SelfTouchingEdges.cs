using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Restores shared edge topology where a portable body carries copies of a self-touching edge.</summary>
    /// <param name="record">The portable body containing the edge copies.</param>
    /// <param name="cancellationToken">Cancels edge matching and topology validation.</param>
    /// <returns>The updated record and number of edge copies removed, or the input record and zero.</returns>
    /// <remarks>Successful output carries explicit radial incidences for the shared edges.</remarks>
    public static (BrepRecord Body, int JoinedCount) GlueSelfTouchingEdges(BrepRecord record,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var body = BrepConverter.ToKernel(record);
        return body.TryGlueSelfTouchingEdges(out var glued, out var count, cancellationToken)
            ? (BrepConverter.ToRecordWithRadialUses(glued), count)
            : (record, 0);
    }
}
