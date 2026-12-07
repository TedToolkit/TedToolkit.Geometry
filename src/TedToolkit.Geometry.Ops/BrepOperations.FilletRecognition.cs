using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Identifies a candidate fillet and its rails in a portable boundary representation.</summary>
    /// <param name="body">The portable body whose tables supply the face and edge IDs.</param>
    /// <param name="face">The face to inspect.</param>
    /// <param name="options">The recognition and rail requirements, or null for the default options.</param>
    /// <param name="railAxis">A single rail direction to test, or null to test both.</param>
    /// <param name="cancellationToken">Cancels rail comparisons and rib sampling.</param>
    /// <returns>The candidate, or null when the face has no eligible rail pair.</returns>
    /// <seealso cref="Brep.RecognizeFilletFace"/>
    public static BrepFilletRecognition? RecognizeFilletFace(BrepRecord body, BrepFaceId face,
        FilletFaceRecognitionOptions? options = null, SurfaceParameterAxis? railAxis = null, CancellationToken cancellationToken = default) =>
        BrepConverter.ToKernel(body).RecognizeFilletFace(face, options, railAxis, cancellationToken);
}
