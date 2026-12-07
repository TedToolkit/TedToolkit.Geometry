using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Removes all inner loops on the selected face and optionally restores its outer boundary.</summary>
    /// <param name="record">The body record supplying the face ID.</param>
    /// <param name="face">The zero-based face ID within the record.</param>
    /// <param name="restoreOuterBoundary">Whether to replace the outer trim with the support's parameter rectangle.</param>
    /// <param name="replaceInBody">Whether to return a copy of the whole body with the edited face.</param>
    /// <param name="cancellationToken">Cancels the edit.</param>
    /// <returns>The edited body or the isolated face as a portable record.</returns>
    public static BrepRecord UntrimFace(BrepRecord record, BrepFaceId face, bool restoreOuterBoundary = false,
        bool replaceInBody = false, CancellationToken cancellationToken = default) =>
        BrepConverter.ToRecordWithRadialUses(BrepConverter.ToKernel(record).UntrimFace(face, restoreOuterBoundary, replaceInBody, cancellationToken));

    /// <summary>Removes the inner loops identified by record edges and optionally restores the outer boundary.</summary>
    /// <param name="record">The body record supplying the face and edge IDs.</param>
    /// <param name="face">The zero-based face ID within the record.</param>
    /// <param name="holeEdges">One edge from each hole to remove. Use an empty selection for outer restoration alone.</param>
    /// <param name="restoreOuterBoundary">Whether to replace the outer trim with the support's parameter rectangle.</param>
    /// <param name="replaceInBody">Whether to return a copy of the whole body with the edited face.</param>
    /// <param name="cancellationToken">Cancels the edit.</param>
    /// <returns>The edited body or the isolated face as a portable record.</returns>
    public static BrepRecord UntrimFace(BrepRecord record, BrepFaceId face, ReadOnlySpan<BrepEdgeId> holeEdges,
        bool restoreOuterBoundary = false, bool replaceInBody = false, CancellationToken cancellationToken = default) =>
        BrepConverter.ToRecordWithRadialUses(BrepConverter.ToKernel(record).UntrimFace(face, holeEdges, restoreOuterBoundary, replaceInBody, cancellationToken));
}
