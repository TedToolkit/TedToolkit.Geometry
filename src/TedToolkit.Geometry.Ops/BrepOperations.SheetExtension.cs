using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>The portable outcome of continuing a sheet from one of its edges.</summary>
/// <param name="Status">The certified result of the continuation.</param>
/// <param name="Body">The new sheet record, or null if the operation made no extension.</param>
/// <param name="WorkableDistance">An established shorter distance, when available.</param>
public readonly record struct BrepSheetExtensionRecord(CertifiedSurfaceExtensionStatus Status, BrepRecord? Body = null,
    double? WorkableDistance = null);

public static partial class BrepOperations
{
    /// <summary>Continues a sheet by a specified distance and returns the resulting record.</summary>
    /// <param name="record">The source sheet.</param>
    /// <param name="edge">Its selected outer edge.</param>
    /// <param name="distance">The finite positive extension in model units.</param>
    /// <param name="continuation">Natural, tangent, or curvature continuation.</param>
    /// <param name="cancellationToken">Cancels conversion and extension.</param>
    /// <returns>The new sheet record or the certified refusal.</returns>
    /// <inheritdoc cref="Brep.ExtendSheet" path="/exception"/>
    public static BrepSheetExtensionRecord ExtendSheet(BrepRecord record, BrepEdgeId edge, double distance,
        CertifiedSurfaceContinuation continuation = CertifiedSurfaceContinuation.Natural, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var result = BrepConverter.ToKernel(record).ExtendSheet(edge, distance, continuation, cancellationToken);
        return new(result.Status, result.Body is { } body ? BrepConverter.ToRecordWithRadialUses(body) : null, result.WorkableDistance);
    }
}
