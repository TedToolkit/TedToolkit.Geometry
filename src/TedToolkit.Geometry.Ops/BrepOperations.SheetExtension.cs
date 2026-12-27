using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>The portable outcome of continuing a sheet from one of its edges.</summary>
/// <param name="Status">The certified result of the continuation.</param>
/// <param name="Body">The new sheet record, or null if the operation made no extension.</param>
/// <param name="WorkableDistance">An established shorter distance, when available.</param>
public readonly record struct BrepSheetExtensionRecord(CertifiedSurfaceExtensionStatus Status, BrepRecord? Body = null,
    double? WorkableDistance = null)
{
    /// <summary>Gets the number of moved pieces whose initial enclosure stayed open during assembly.</summary>
    public int UnprovedMovedPieces { get; init; }

    /// <summary>Gets the return check on a single curved side, or null when that check did not apply.</summary>
    public SheetExtensionReturnStatus? ReturnCheck { get; init; }
}

/// <summary>A portable sheet extension with the reason a whole-side request fell back to the midpoint.</summary>
/// <param name="Result">The extension or its geometric refusal.</param>
/// <param name="MiddleOnly">The offset refusal if only the midpoint extension succeeded.</param>
public readonly record struct BrepMeasuredSheetExtensionRecord(BrepSheetExtensionRecord Result, SheetMiddleOnly? MiddleOnly);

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
        return SaveSheetExtension(result);
    }

    /// <summary>Extends a sheet using the requested distance measure and carries any fallback into the result.</summary>
    /// <param name="record">The original sheet record.</param>
    /// <param name="edge">The outer edge to move.</param>
    /// <param name="distance">The finite positive distance in model units.</param>
    /// <param name="measure">Where to measure the extension along a complete curved side.</param>
    /// <param name="continuation">Direct spline continuation. Tangent reflects the end span and Ruled continues along straight tangents.</param>
    /// <param name="cancellationToken">Cancels the operation before conversion or during extension.</param>
    /// <returns>The output record and the reason for using the middle of the selected side, if applicable.</returns>
    /// <inheritdoc cref="Brep.ExtendSheetMeasured" path="/exception"/>
    public static BrepMeasuredSheetExtensionRecord ExtendSheetMeasured(BrepRecord record, BrepEdgeId edge, double distance,
        SheetExtensionMeasure measure = SheetExtensionMeasure.AllAlong,
        CertifiedSurfaceContinuation continuation = CertifiedSurfaceContinuation.Natural, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var outcome = BrepConverter.ToKernel(record).ExtendSheetMeasured(edge, distance, measure, continuation, cancellationToken);
        return new(SaveSheetExtension(outcome.Result), outcome.MiddleOnly);
    }

    /// <summary>Continues an edge using the sheet command's tangent or higher-order law and checks the new strip.</summary>
    /// <param name="record">The source sheet with radial edge uses.</param>
    /// <param name="edge">The outer edge to move.</param>
    /// <param name="distance">The finite positive distance in model units.</param>
    /// <param name="mode">The continuation requested by the sheet feature.</param>
    /// <param name="measure">Where to meet the distance on a curved side.</param>
    /// <param name="cancellationToken">Cancels the conversion, construction or contact check.</param>
    /// <returns>The output record or its refusal, including any midpoint note and return check.</returns>
    /// <inheritdoc cref="Brep.ExtendSheetFeature" path="/exception"/>
    public static BrepMeasuredSheetExtensionRecord ExtendSheetFeature(BrepRecord record, BrepEdgeId edge, double distance,
        SheetExtensionMode mode, SheetExtensionMeasure measure = SheetExtensionMeasure.AllAlong,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var growth = BrepConverter.ToKernel(record).ExtendSheetFeature(edge, distance, mode, measure, cancellationToken);
        return new(SaveSheetExtension(growth.Result), growth.MiddleOnly);
    }

    /// <summary>Extends a pair of rectangular sheet ends to form a shared edge.</summary>
    /// <param name="record">A sheet record. Components separate from the chosen corner retain their own topology.</param>
    /// <param name="ends">Two different boundary edge IDs from the source record.</param>
    /// <param name="continuation">The planar continuation used for both strips.</param>
    /// <param name="cancellationToken">Cancels selection and sewing.</param>
    /// <returns>A record with radial edge uses and the same face order.</returns>
    /// <remarks>Only the connected component containing the selected pair participates in the reach search.
    /// The support and topology restrictions of <see cref="Brep.ExtendSheetCorner"/> apply.</remarks>
    public static BrepRecord ExtendSheetCorner(BrepRecord record, ReadOnlySpan<BrepEdgeId> ends,
        CertifiedSurfaceContinuation continuation = CertifiedSurfaceContinuation.Natural, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var source = BrepConverter.ToKernel(record);
        return BrepConverter.ToRecordWithRadialUses(source.ExtendSheetCorner(ends, continuation, cancellationToken));
    }

    private static BrepSheetExtensionRecord SaveSheetExtension(BrepSheetExtension result)
    {
        var output = result.Body is { } body ? BrepConverter.ToRecordWithRadialUses(body) : null;
        return new(result.Status, output, result.WorkableDistance)
        {
            UnprovedMovedPieces = result.UnprovedMovedPieces,
            ReturnCheck = result.ReturnCheck,
        };
    }
}
