using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Retains the geometry of a portable B-rep on the negative side of a plane, with an open section.</summary>
    /// <param name="body">The source B-rep record.</param>
    /// <inheritdoc cref="Brep.CutWithPlane" path="/param[@name='plane' or @name='cancellationToken']|/exception"/>
    /// <returns>The cut record, or the source record when the cut leaves it intact.</returns>
    public static BrepRecord CutWithPlane(BrepRecord body, Plane3d plane, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var source = BrepConverter.ToKernel(body, validateTopology: true);
        var result = source.CutWithPlane(plane, cancellationToken);
        return ReferenceEquals(result, source) ? body : BrepConverter.ToRecordWithRadialUses(result);
    }
}
