using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Morphs an entire body when the map is affine over its enclosing box.</summary>
    /// <param name="map">The validated surface morph.</param>
    /// <param name="body">The transformed body on success.</param>
    /// <returns>True when the map's affine regime encloses the body and the transform can carry its geometry.</returns>
    /// <exception cref="ArgumentNullException">The map is null.</exception>
    public bool TryMorphAffine(SurfaceMorphMap map, [NotNullWhen(true)] out Brep? body)
    {
        ArgumentNullException.ThrowIfNull(map);
        body = null;
        try
        {
            if (!map.TryGetAffineTransform(GetBounds(), out var transform))
                return false;
            body = transform == Transform3d.Identity ? this : Transform(transform);
            return true;
        }
        catch (Exception exception) when (exception is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }
}
