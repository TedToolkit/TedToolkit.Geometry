// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the candidate validation gate in solidcore-ops/src/heal.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Identifies why the spline span repair retained or replaced a portable body.</summary>
public enum BrepDegenerateSpanRepairStatus
{
    /// <summary>No candidate span was certified for removal.</summary>
    NoCertifiedCut,
    /// <summary>The original body already passed full validation.</summary>
    AlreadyValid,
    /// <summary>The candidate did not reduce failures without introducing or increasing a failure class.</summary>
    ValidationDidNotImprove,
    /// <summary>The candidate passed the repair acceptance checks.</summary>
    Repaired,
    /// <summary>The candidate has no faces or lost the original body's certified outward solid status.</summary>
    ResultContractNotMet,
}

/// <summary>Represents a portable spline span repair and its diagnostic evidence.</summary>
/// <param name="Body">The accepted record, or the original record when the candidate was refused.</param>
/// <param name="Status">The acceptance decision.</param>
/// <param name="Cuts">The certified cuts performed on the candidate in the input edge order.</param>
/// <param name="Refusals">Candidate span removals that could not be certified.</param>
/// <param name="Before">The original validation report when a cut was certified.</param>
/// <param name="After">The candidate validation report when the original had validation failures.</param>
public sealed record BrepDegenerateSpanRepair(BrepRecord Body, BrepDegenerateSpanRepairStatus Status,
    IReadOnlyList<BrepDegenerateSpanCut> Cuts, IReadOnlyList<BrepDegenerateSpanRefusal> Refusals,
    BrepValidationReport? Before = null, BrepValidationReport? After = null);

public static partial class BrepOperations
{
    /// <summary>Repairs a portable body by removing certified near-point spans from its spatial edge splines.</summary>
    /// <param name="record">The portable body in its original entity order.</param>
    /// <param name="cancellationToken">Cancels the repair or full body checks.</param>
    /// <returns>The repair decision, the retained record, and the evidence used to decide it.</returns>
    /// <remarks>A candidate keeps the topology and tolerances. It is returned only if full validation
    /// reports fewer failures without increasing any managed failure class. An outward solid must retain
    /// that status after repair.</remarks>
    /// <exception cref="ArgumentNullException">The record is null.</exception>
    /// <exception cref="ArgumentException">The record cannot be converted to a kernel body.</exception>
    /// <exception cref="NotSupportedException">The record or replacement uses an unsupported representation.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static BrepDegenerateSpanRepair HealDegenerateEdgeSpans(BrepRecord record, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var body = BrepConverter.ToKernel(record);
        var candidate = body.CutDegenerateEdgeSpans(cancellationToken);
        if (candidate.Cuts.Count == 0)
            return new(record, BrepDegenerateSpanRepairStatus.NoCertifiedCut, candidate.Cuts, candidate.Refusals);

        var before = body.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken);
        if (before.IsValid)
            return new(record, BrepDegenerateSpanRepairStatus.AlreadyValid, candidate.Cuts, candidate.Refusals, before);

        var after = candidate.Body.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken);
        if (!ValidationFailuresImproved(before, after))
            return new(record, BrepDegenerateSpanRepairStatus.ValidationDidNotImprove, candidate.Cuts, candidate.Refusals, before, after);
        if (!MeetsToleranceRepairContract(body, candidate.Body, cancellationToken))
            return new(record, BrepDegenerateSpanRepairStatus.ResultContractNotMet, candidate.Cuts, candidate.Refusals, before, after);

        return new(BrepConverter.ToRecordWithRadialUses(candidate.Body), BrepDegenerateSpanRepairStatus.Repaired,
            candidate.Cuts, candidate.Refusals, before, after);
    }

    private static bool ValidationFailuresImproved(BrepValidationReport before, BrepValidationReport after)
    {
        var prior = ReadValidationFailureCounts(before);
        var next = ReadValidationFailureCounts(after);
        return next.Values.Sum() < prior.Values.Sum() &&
            next.All(pair => pair.Value <= prior.GetValueOrDefault(pair.Key));
    }

    private static bool MeetsToleranceRepairContract(Brep original, Brep candidate, CancellationToken cancellationToken) =>
        !candidate.Faces.IsEmpty && (!original.IsManifoldSolid ||
            original.CheckOutwardSolid(cancellationToken: cancellationToken).Status != BrepSolidCheckStatus.Outward ||
            candidate.CheckOutwardSolid(cancellationToken: cancellationToken).Status == BrepSolidCheckStatus.Outward);

    private static Dictionary<(int Phase, BrepTopologyEntity Entity, int Kind), int> ReadValidationFailureCounts(BrepValidationReport report) =>
        report.TopologyIssues.Select(issue => (0, issue.Entity, (int)issue.Kind))
            .Concat(report.VertexToleranceIssues.Select(issue => (1, BrepTopologyEntity.Vertex, (int)issue.Kind)))
            .Concat(report.Findings.Where(finding => finding.Severity != BrepValidationSeverity.Warning)
                .Select(finding => (2, finding.Entity, (int)finding.Kind)))
            .GroupBy(key => key).ToDictionary(group => group.Key, group => group.Count());
}
