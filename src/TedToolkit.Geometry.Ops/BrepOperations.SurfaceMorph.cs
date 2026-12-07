using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Morphs a portable body when its source volume lies in the surface map's affine regime.</summary>
    /// <param name="body">The portable body to transform.</param>
    /// <param name="map">The validated map between base and target surfaces.</param>
    /// <param name="result">The transformed portable body on success.</param>
    /// <returns>True when the complete body's geometry can follow one affine transform.</returns>
    /// <exception cref="ArgumentNullException">The body or map is null.</exception>
    /// <exception cref="ArgumentException">The body record contains invalid geometry.</exception>
    public static bool TryMorphAffine(BrepRecord body, SurfaceMorphMap map, [NotNullWhen(true)] out BrepRecord? result)
    {
        result = null;
        if (!BrepConverter.ToKernel(body).TryMorphAffine(map, out var transformed))
            return false;
        result = BrepConverter.ToRecord(transformed);
        return true;
    }

    /// <summary>Morphs a portable body and verifies the refitted shared geometry.</summary>
    /// <param name="body">The portable body.</param>
    /// <param name="map">The prepared surface morph.</param>
    /// <param name="tolerance">The finite positive model-space refit limit.</param>
    /// <param name="result">The portable transformed body on success.</param>
    /// <param name="cancellationToken">Cancels fitting and solid verification.</param>
    /// <returns>True when the affine transform or the whole-body refit succeeds.</returns>
    /// <inheritdoc cref="Brep.TryMorph" path="/remarks"/>
    /// <exception cref="ArgumentNullException">The body or map is null.</exception>
    /// <exception cref="ArgumentException">The body record or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryMorph(BrepRecord body, SurfaceMorphMap map, double tolerance,
        [NotNullWhen(true)] out BrepRecord? result, CancellationToken cancellationToken = default)
    {
        result = null;
        if (!BrepConverter.ToKernel(body).TryMorph(map, tolerance, out var transformed, cancellationToken))
            return false;
        result = BrepConverter.ToRecord(transformed);
        return true;
    }
}
