using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Estimates the reach of an offset face in a portable body.</summary>
    /// <param name="body">The source body in record form.</param>
    /// <param name="faceUse">The face and the side determining the radial neighbors.</param>
    /// <param name="distance">The finite signed normal offset of the face and its moving neighbors.</param>
    /// <param name="fixedFaces">Faces whose supports remain in place.</param>
    /// <param name="tangencyToleranceRadians">The nonnegative angle in radians up to π/2 for parallel directions.</param>
    /// <param name="cancellationToken">Cancels the boundary scan.</param>
    /// <returns>The sampled reach in model units, or null for a face without a neighboring face on that side.</returns>
    /// <seealso cref="Brep.GetOffsetExtensionReach"/>
    public static double? GetOffsetExtensionReach(BrepRecord body, BrepFaceUse faceUse, double distance,
        ReadOnlySpan<BrepFaceId> fixedFaces = default, double tangencyToleranceRadians = 1e-3,
        CancellationToken cancellationToken = default) => BrepConverter.ToKernel(body)
        .GetOffsetExtensionReach(faceUse, distance, fixedFaces, tangencyToleranceRadians, cancellationToken);

    /// <summary>Bounds the local reach and support shift after replacing surfaces in a portable body.</summary>
    /// <param name="body">The source body in record form.</param>
    /// <param name="faceUse">The face and side supplying the radial neighbors.</param>
    /// <param name="replacements">Distinct face IDs paired with replacement support records.</param>
    /// <param name="tangencyToleranceRadians">The parallel-plane threshold in radians from zero to π/2.</param>
    /// <param name="cancellationToken">Cancels the boundary and corner scans.</param>
    /// <param name="retainedSupports">Alternate support records for faces that stay in place.</param>
    /// <returns>The bounds and edge classifications, or null for a face without a neighbor on the given side.</returns>
    /// <seealso cref="Brep.GetLocalOffsetReach"/>
    public static BrepLocalOffsetReach? GetLocalOffsetReach(BrepRecord body, BrepFaceUse faceUse,
        ReadOnlySpan<(BrepFaceId Face, SurfaceRecord Surface)> replacements, double tangencyToleranceRadians = 1e-3,
        CancellationToken cancellationToken = default, ReadOnlySpan<(BrepFaceId Face, SurfaceRecord Surface)> retainedSupports = default)
    {
        return BrepConverter.ToKernel(body).GetLocalOffsetReach(faceUse, ConvertSupports(replacements),
            tangencyToleranceRadians, cancellationToken, ConvertSupports(retainedSupports));

        static BrepFaceReplacement[] ConvertSupports(ReadOnlySpan<(BrepFaceId Face, SurfaceRecord Surface)> supports)
        {
            var converted = new BrepFaceReplacement[supports.Length];
            for (var i = 0; i < supports.Length; i++)
                converted[i] = new(supports[i].Face, SurfaceConverter.ToKernel(supports[i].Surface));
            return converted;
        }
    }
}
