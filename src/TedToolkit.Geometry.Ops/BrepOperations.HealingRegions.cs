using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Removes shared contact slits and separates the affected shells of a portable body.</summary>
    /// <param name="record">The portable body.</param>
    /// <param name="cancellationToken">Cancels loop detection or shell partition.</param>
    /// <returns>The regularized body, or the original record when no slit is removed.</returns>
    public static BrepRecord RemoveTouchingSolidSlitLoops(BrepRecord record, CancellationToken cancellationToken = default)
    {
        var body = BrepConverter.ToKernel(record);
        var result = body.RemoveTouchingSolidSlitLoops(cancellationToken);
        return ReferenceEquals(result, body) ? record : BrepConverter.ToRecordWithRadialUses(result);
    }

    /// <summary>Splits disconnected face shells and regroups bounded regions of a portable body.</summary>
    /// <param name="record">The portable body.</param>
    /// <param name="cancellationToken">Cancels connectivity and containment searches.</param>
    /// <returns>The repaired body, or the input record when the shell assignments stay the same.</returns>
    public static BrepRecord SplitDisconnectedShells(BrepRecord record, CancellationToken cancellationToken = default)
    {
        var body = BrepConverter.ToKernel(record);
        var result = body.SplitDisconnectedShells(cancellationToken);
        return ReferenceEquals(result, body) ? record : BrepConverter.ToRecordWithRadialUses(result);
    }

    /// <summary>Separates closed face-side components in a portable body.</summary>
    /// <param name="record">The portable body.</param>
    /// <param name="cancellationToken">Cancels traversal, shell placement, or publication.</param>
    /// <returns>The repartitioned record and reports for the attempted region splits.</returns>
    /// <remarks>The reported input and output shell IDs are in the kernel order reconstructed from each record.</remarks>
    public static (BrepRecord Body, ImmutableArray<BrepSheetRegionRepairAttempt> Attempts) RepairClosedSheetRegions(
        BrepRecord record, CancellationToken cancellationToken = default)
    {
        var body = BrepConverter.ToKernel(record);
        var result = body.RepairClosedSheetRegions(cancellationToken);
        if (ReferenceEquals(body, result.Body))
            return (record, result.Attempts);

        var exported = BrepConverter.ToRecordWithRadialUses(result.Body);
        var attempts = result.Attempts.ToBuilder();
        for (var i = 0; i < attempts.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var attempt = attempts[i];
            if (attempt.NewRegion is { } region)
                attempts[i] = attempt with { NewShell = LocateExportedSheetShell(exported, region, attempt.Seed) };
        }
        return (exported, attempts.ToImmutable());
    }

    private static BrepShellId LocateExportedSheetShell(BrepRecord record, BrepRegionId region, BrepFaceUse seed)
    {
        var index = 0;
        for (var i = 0; i < region.Index; i++)
            index += record.Regions[i].Shells.Length;
        foreach (var use in record.Regions[region.Index].Shells)
        {
            if (record.Shells[use.Shell].Faces.Any(face => face.Face == seed.Face.Index &&
                    (face.IsReversed ^ use.IsReversed) == seed.IsReversed))
                return new(index);
            index++;
        }
        throw new InvalidOperationException("The repaired sheet side is missing from its exported region.");
    }

    /// <summary>Repairs the exterior and material labels in a portable body.</summary>
    /// <param name="record">The portable body.</param>
    /// <param name="repaired">The repaired record on success, or the input record on failure.</param>
    /// <param name="exteriorMarkedSolid">Whether an import reported that the exterior of a multi-region body was marked solid.</param>
    /// <param name="cancellationToken">Cancels region classification or remapping.</param>
    /// <returns>True when the body's applicable region labels have been confirmed or repaired.</returns>
    public static bool TryRepairExteriorRegion(BrepRecord record, out BrepRecord repaired,
        bool exteriorMarkedSolid = false, CancellationToken cancellationToken = default)
    {
        var body = BrepConverter.ToKernel(record);
        var success = body.TryRepairExteriorRegion(out var result, exteriorMarkedSolid, cancellationToken);
        repaired = ReferenceEquals(body, result) ? record : BrepConverter.ToRecordWithRadialUses(result);
        return success;
    }

    /// <summary>Classifies the void and material regions of a portable nested body.</summary>
    /// <param name="record">The portable body with an exterior region first.</param>
    /// <param name="classified">The classified record on success, or the input record on failure.</param>
    /// <param name="cancellationToken">Cancels traversal of the shells.</param>
    /// <returns>True when the nested traversal finishes.</returns>
    public static bool TryClassifyNestedRegions(BrepRecord record, out BrepRecord classified,
        CancellationToken cancellationToken = default)
    {
        var body = BrepConverter.ToKernel(record);
        var success = body.TryClassifyNestedRegions(out var result, cancellationToken);
        classified = ReferenceEquals(body, result) ? record : BrepConverter.ToRecordWithRadialUses(result);
        return success;
    }
}
