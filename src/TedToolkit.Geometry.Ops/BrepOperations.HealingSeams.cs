using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Subdivides the boundary edges of a portable body at natural periodic seams.</summary>
    /// <param name="record">The portable body.</param>
    /// <param name="cancellationToken">Cancels diagnosis or topology editing.</param>
    /// <returns>The portable result and the before and after findings for the attempted faces.</returns>
    public static (BrepRecord Body, ImmutableArray<BrepSeamEdgeRepair> Attempts) RepairCrossedBoundarySeams(
        BrepRecord record, CancellationToken cancellationToken = default)
    {
        var body = BrepConverter.ToKernel(record);
        var report = body.RepairCrossedBoundarySeams(cancellationToken);
        return (ReferenceEquals(body, report.Body) ? record : BrepConverter.ToRecordWithRadialUses(report.Body), report.Attempts);
    }

    /// <summary>Splits edges of a portable body that cross a natural surface pole.</summary>
    /// <param name="record">The portable body.</param>
    /// <param name="cancellationToken">Cancels diagnosis or topology editing.</param>
    /// <returns>The portable result and the split outcome for each attempted crossing.</returns>
    public static (BrepRecord Body, ImmutableArray<BrepPoleEdgeSplit> Attempts) RepairCrossedBoundaryPoles(
        BrepRecord record, CancellationToken cancellationToken = default)
    {
        var body = BrepConverter.ToKernel(record);
        var report = body.RepairCrossedBoundaryPoles(cancellationToken);
        return (ReferenceEquals(body, report.Body) ? record : BrepConverter.ToRecordWithRadialUses(report.Body), report.Attempts);
    }

    /// <summary>Attempts to relocate problematic periodic seams in a portable body.</summary>
    /// <param name="record">The portable body.</param>
    /// <param name="cancellationToken">Cancels seam detection, relocation, and verification.</param>
    /// <returns>The portable result and the findings and movement for each attempted face.</returns>
    public static (BrepRecord Body, ImmutableArray<BrepFaceSeamRelocation> Attempts) RelocateProblemFaceSeams(
        BrepRecord record, CancellationToken cancellationToken = default)
    {
        var body = BrepConverter.ToKernel(record);
        var report = body.RelocateProblemFaceSeams(cancellationToken);
        return (ReferenceEquals(body, report.Body) ? record : BrepConverter.ToRecordWithRadialUses(report.Body), report.Attempts);
    }

    /// <summary>Partitions faces of a portable body along their missing periodic seams.</summary>
    /// <param name="record">The portable body.</param>
    /// <param name="cancellationToken">Cancels diagnosis or topology editing.</param>
    /// <returns>The portable result and the patches added for each attempted face.</returns>
    public static (BrepRecord Body, ImmutableArray<BrepFaceSeamPartition> Attempts) RepairMissingFaceSeams(
        BrepRecord record, CancellationToken cancellationToken = default)
    {
        var body = BrepConverter.ToKernel(record);
        var report = body.RepairMissingFaceSeams(cancellationToken);
        return (ReferenceEquals(body, report.Body) ? record : BrepConverter.ToRecordWithRadialUses(report.Body), report.Attempts);
    }
}
