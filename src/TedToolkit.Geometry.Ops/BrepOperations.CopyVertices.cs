using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Copies selected vertices from a portable B-rep as independent point shells.</summary>
    /// <param name="source">The source body record.</param>
    /// <inheritdoc cref="Brep.CopyVertices" path="/param|/exception"/>
    /// <returns>The resulting record and the copied vertex IDs in input order.</returns>
    public static (BrepRecord Body, ImmutableArray<BrepVertexId> Vertices) CopyVertices(BrepRecord source,
        ReadOnlySpan<BrepVertexId> vertices, BrepRecord? destination = null, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var input = BrepConverter.ToKernel(source, validateTopology: true);
        var target = destination is null ? null : BrepConverter.ToKernel(destination, validateTopology: true);
        var (body, ids) = input.CopyVertices(vertices, target, cancellationToken);
        return (destination is not null && ReferenceEquals(body, target) ? destination : BrepConverter.ToRecordWithRadialUses(body), ids);
    }
}
