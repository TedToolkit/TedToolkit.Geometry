using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Reflects a portable B-rep across a plane.</summary>
    /// <param name="body">The source record.</param>
    /// <param name="plane">The mirror plane.</param>
    /// <returns>The reflected record, including radial ordering.</returns>
    /// <inheritdoc cref="Brep.Mirror" path="/exception"/>
    public static BrepRecord Mirror(BrepRecord body, Plane3d plane) =>
        BrepConverter.ToRecordWithRadialUses(BrepConverter.ToKernel(body).Mirror(plane));
}
