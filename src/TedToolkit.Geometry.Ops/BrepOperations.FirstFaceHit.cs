using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Finds the nearest trimmed face struck by a forward ray against the supplied B-rep record.</summary>
    /// <param name="record">The B-rep to query.</param>
    /// <param name="origin">The finite start of the ray.</param>
    /// <param name="direction">A finite nonzero direction, normalized before the search.</param>
    /// <returns>The contact in the record's face order, or null when the ray misses.</returns>
    public static BrepFaceRayHit? FindFirstFaceHit(BrepRecord record, Point3d origin, Vector3d direction) =>
        BrepConverter.ToKernel(record).FindFirstFaceHit(origin, direction);
}
