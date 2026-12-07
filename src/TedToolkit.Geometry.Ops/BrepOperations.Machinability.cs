using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Measures machining accessibility and thin walls on a portable B-rep.</summary>
    /// <param name="body">The body record.</param>
    /// <param name="setups">The directions from the body toward the cutter.</param>
    /// <param name="minimumWall">The finite wall-thickness threshold in model units.</param>
    /// <param name="cancellationToken">Cancels conversion and analysis.</param>
    /// <returns>The findings with the record's edge and face IDs.</returns>
    public static MachinabilityReport AnalyzeMachinability(BrepRecord body, ReadOnlySpan<Vector3d> setups,
        double minimumWall, CancellationToken cancellationToken = default) =>
        BrepConverter.ToKernel(body).AnalyzeMachinability(setups, minimumWall, cancellationToken);
}
