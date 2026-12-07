using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Measures the topology properties used to select the initial healing edits.</summary>
    /// <param name="record">The portable body.</param>
    /// <param name="cancellationToken">Cancels edge and face measurements.</param>
    /// <returns>Measurements and findings in the input record's topology order.</returns>
    public static BrepHealingAnalysis AnalyzeHealing(BrepRecord record, CancellationToken cancellationToken = default) =>
        BrepConverter.ToKernel(record).AnalyzeHealing(cancellationToken);

    /// <summary>Normalizes the stored body, face, edge and vertex tolerances.</summary>
    /// <param name="record">The portable body.</param>
    /// <param name="cancellationToken">Cancels tolerance normalization.</param>
    /// <returns>The updated record, the source measurements and the selected size class.</returns>
    public static (BrepRecord Body, BrepHealingAnalysis Analysis, double ModelSizeEstimate) NormalizeHealingTolerances(
        BrepRecord record, CancellationToken cancellationToken = default)
    {
        var result = BrepConverter.ToKernel(record).NormalizeHealingTolerances(cancellationToken);
        return (BrepConverter.ToRecordWithRadialUses(result.Body), result.Analysis, result.ModelSizeEstimate);
    }

    /// <summary>Finds the initial coincident vertex pairs in a portable body.</summary>
    /// <param name="record">The portable body.</param>
    /// <param name="cancellationToken">Cancels the voxel scan.</param>
    /// <returns>The pairs and gap distribution in input order.</returns>
    public static BrepVertexCoincidenceAnalysis FindHealingVertexCoincidences(BrepRecord record, CancellationToken cancellationToken = default) =>
        BrepConverter.ToKernel(record).FindHealingVertexCoincidences(cancellationToken);

    /// <summary>Merges coincident vertices in the portable body and reports each decision.</summary>
    /// <param name="record">The portable body.</param>
    /// <param name="cancellationToken">Cancels the candidate scans or edits.</param>
    /// <returns>The resulting record, initial pairs, and merge decisions in source IDs.</returns>
    public static (BrepRecord Body, BrepVertexCoincidenceAnalysis Analysis, ImmutableArray<BrepHealingVertexMerge> Merges,
        ImmutableArray<BrepCoincidentVertexPair> Refusals) MergeHealingCoincidentVertices(BrepRecord record,
        CancellationToken cancellationToken = default)
    {
        var result = BrepConverter.ToKernel(record).MergeHealingCoincidentVertices(cancellationToken);
        return (result.Merges.IsEmpty ? record : BrepConverter.ToRecordWithRadialUses(result.Body), result.Analysis, result.Merges, result.Refusals);
    }

    /// <summary>Squeezes open degenerate edges or deletes supported closed degenerate edges in a portable body.</summary>
    /// <param name="record">The portable body.</param>
    /// <param name="cancellationToken">Cancels the candidate scans or edits.</param>
    /// <returns>The resulting record and decisions in source IDs.</returns>
    public static (BrepRecord Body, ImmutableArray<BrepDegenerateEdgeEdit> Edits, ImmutableArray<BrepEdgeId> RefusedEdges)
        RepairDegenerateEdges(BrepRecord record, CancellationToken cancellationToken = default)
    {
        var result = BrepConverter.ToKernel(record).RepairDegenerateEdges(cancellationToken);
        return (result.Edits.IsEmpty ? record : BrepConverter.ToRecordWithRadialUses(result.Body), result.Edits, result.RefusedEdges);
    }

    /// <summary>Removes degenerate faces and their released wire and point topology from a portable body.</summary>
    /// <param name="record">The portable body.</param>
    /// <param name="cancellationToken">Cancels classification or topology edits.</param>
    /// <returns>The portable result and decisions in input face IDs.</returns>
    /// <remarks>This operation can read faces whose boundaries consist entirely of vertex loops.</remarks>
    public static (BrepRecord Body, ImmutableArray<BrepFaceId> Candidates, ImmutableArray<BrepFaceId> RemovedFaces,
        ImmutableArray<BrepFaceId> RefusedFaces) RepairDegenerateFaces(BrepRecord record, CancellationToken cancellationToken = default)
    {
        var result = BrepConverter.ToKernelForFaceHealing(record).RepairDegenerateFaces(cancellationToken);
        return (result.RemovedFaces.IsEmpty ? record : BrepConverter.ToRecordWithRadialUses(result.Body),
            result.Candidates, result.RemovedFaces, result.RefusedFaces);
    }
}
