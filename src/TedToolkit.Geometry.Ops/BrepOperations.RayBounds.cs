using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Returns the conservative ray-culling bounds of a portable body.</summary>
    /// <param name="body">The body record.</param>
    /// <param name="cancellationToken">Cancels the enclosure query.</param>
    /// <returns>The finite ordered enclosure.</returns>
    /// <inheritdoc cref="Brep.GetRayBounds" path="/remarks|/exception"/>
    public static Bounds3d GetRayBounds(BrepRecord body, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        cancellationToken.ThrowIfCancellationRequested();
        var bounds = BrepConverter.ToKernel(body).GetRayBounds(cancellationToken);
        if (bounds.IsInitial)
            throw new InvalidOperationException("An empty body has no finite ray enclosure.");
        return bounds;
    }
}
