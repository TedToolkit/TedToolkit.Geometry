using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Checks a portable round result for crossing boundaries of its planar neighbors.</summary>
    /// <param name="body">The portable result whose face and edge tables supply the IDs.</param>
    /// <param name="roundedFaces">The IDs of the faces made by the round.</param>
    /// <param name="cancellationToken">Cancels between queries.</param>
    /// <returns>Crossing witnesses in face-ID order.</returns>
    /// <seealso cref="Brep.FindRoundBoundaryCrossings"/>
    public static BrepRoundBoundaryCrossing[] FindRoundBoundaryCrossings(BrepRecord body, ReadOnlySpan<BrepFaceId> roundedFaces,
        CancellationToken cancellationToken = default) => BrepConverter.ToKernel(body).FindRoundBoundaryCrossings(roundedFaces, cancellationToken);
}
