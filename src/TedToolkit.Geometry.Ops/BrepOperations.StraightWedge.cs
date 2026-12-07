using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Reads the wedge of a straight edge between two planar material faces of a portable B-rep.</summary>
    /// <param name="body">The complete portable body.</param>
    /// <param name="edge">The edge ID in the input record.</param>
    /// <param name="wedge">The wedge geometry and input topology IDs on success.</param>
    /// <returns>True when the faces form a corner and no other edge incident to either endpoint is concave.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="body"/> is null.</exception>
    /// <exception cref="ArgumentException">The body record is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID is outside the input record.</exception>
    /// <exception cref="ArithmeticException">A required geometric evaluation exceeds double precision.</exception>
    /// <exception cref="NotSupportedException">The record contains an unsupported geometry representation.</exception>
    public static bool TryGetStraightWedge(BrepRecord body, BrepEdgeId edge, out BrepStraightWedge wedge)
    {
        ArgumentNullException.ThrowIfNull(body);
        return BrepConverter.ToKernel(body, validateTopology: true).TryGetStraightWedge(edge, out wedge);
    }
}
