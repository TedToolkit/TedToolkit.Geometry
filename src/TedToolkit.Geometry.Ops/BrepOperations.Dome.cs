using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Replaces a portable solid's planar face with a domed cap.</summary>
    /// <param name="body">The portable solid.</param>
    /// <param name="face">The face index in the record.</param>
    /// <param name="height">The positive distance from the face centroid to the apex.</param>
    /// <param name="shape">The shape of the meridian.</param>
    /// <param name="result">The portable solid with the dome on success.</param>
    /// <param name="refusal">The reason the dome could not be built.</param>
    /// <param name="reverse">Requests an inward dome.</param>
    /// <param name="cancellationToken">Cancels boundary reading and face removal.</param>
    /// <returns>True when the dome was sewn onto the solid.</returns>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face index or shape is invalid.</exception>
    public static bool TryCreateDome(BrepRecord body, BrepFaceId face, double height, DomeShape shape,
        [NotNullWhen(true)] out BrepRecord? result, out DomeRefusal refusal, bool reverse = false,
        CancellationToken cancellationToken = default)
    {
        result = null;
        if (!BrepConverter.ToKernel(body).TryCreateDome(face, height, shape, out var domed, out refusal, reverse, cancellationToken))
            return false;
        result = BrepConverter.ToRecord(domed);
        return true;
    }
}
