using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Reseams a full periodic band and updates the neighboring cap trims in a portable body.</summary>
    /// <param name="source">The source snapshot.</param>
    /// <param name="face">The band face in the source snapshot.</param>
    /// <param name="parameter">A finite interior parameter of the band's closed axis.</param>
    /// <param name="result">The updated body, or the source when the seam cannot be moved.</param>
    /// <param name="cancellationToken">Cancels boundary recognition and rebuilding.</param>
    /// <returns>True when the seam moved while preserving the covered geometry.</returns>
    public static bool TryMovePeriodicBandSeam(BrepRecord source, BrepFaceId face, double parameter, out BrepRecord result,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var body = BrepConverter.ToKernel(source, validateTopology: true);
        if (body.TryMovePeriodicBandSeam(face, parameter, out var moved, cancellationToken))
        {
            result = BrepConverter.ToRecordWithRadialUses(moved);
            return true;
        }
        result = source;
        return false;
    }
}
