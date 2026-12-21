using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Gets the two extreme points of the exact trim curves of selected portable faces.</summary>
    /// <param name="body">The portable boundary representation.</param>
    /// <inheritdoc cref="Brep.GetFaceBoundaryEnds" path="/param|/returns|/exception"/>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    public static (Point3d Minimum, Point3d Maximum)? GetFaceBoundaryEnds(BrepRecord body,
        ReadOnlySpan<BrepFaceId> faces, Vector3d axis, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        cancellationToken.ThrowIfCancellationRequested();
        return BrepConverter.ToKernel(body).GetFaceBoundaryEnds(faces, axis, cancellationToken);
    }
}
