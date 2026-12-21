using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Searches the selected portable face for its smallest principal radius of curvature.</summary>
    /// <param name="record">The portable B-rep whose face is measured.</param>
    /// <param name="face">The face index in this snapshot.</param>
    /// <param name="cancellationToken">Cancels trim preparation, sampling and refinement.</param>
    /// <returns>The smallest radius found and its corresponding point, or null for a flat face or an empty regular trim region.</returns>
    /// <remarks>The search is sampled and refined within the trimmed face. A sharper unsampled region may be missed.</remarks>
    public static FaceMinimumRadius? GetFaceMinimumRadius(BrepRecord record, BrepFaceId face,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(record);
        cancellationToken.ThrowIfCancellationRequested();
        return BrepConverter.ToKernel(record).GetFaceMinimumRadius(face, cancellationToken);
    }
}
