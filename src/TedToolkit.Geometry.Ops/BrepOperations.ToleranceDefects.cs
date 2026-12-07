// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts heal_tolerance_defects in solidcore-ops/src/heal.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Identifies the outcome of certifying and checking a tolerance defect repair.</summary>
public enum BrepToleranceDefectRepairStatus
{
    /// <summary>No repair could be certified, so full validation was skipped.</summary>
    NoCertifiedEdit,
    /// <summary>The original body already passed full validation.</summary>
    AlreadyValid,
    /// <summary>The candidate failed to reduce failures or increased a failure class.</summary>
    ValidationDidNotImprove,
    /// <summary>The candidate has no faces or lost the original body's certified outward solid status.</summary>
    ResultContractNotMet,
    /// <summary>The candidate satisfied the result contract and improved full validation.</summary>
    Repaired,
}

/// <summary>Represents the published body and the checks made on the repair candidate.</summary>
/// <param name="Body">The repaired record or the original record when the candidate was refused.</param>
/// <param name="Status">The publication decision.</param>
/// <param name="Edits">The certificates and refusals from the candidate, identified in the input record.</param>
/// <param name="FaceSources">For each face in the published record, the corresponding face in the input record.</param>
/// <param name="Before">The full validation findings for the input, when checked.</param>
/// <param name="After">The full validation findings for the candidate, when checked.</param>
public sealed record BrepToleranceDefectRepair(BrepRecord Body, BrepToleranceDefectRepairStatus Status,
    BrepToleranceDefectEdits Edits, IReadOnlyList<BrepFaceId> FaceSources,
    BrepValidationReport? Before = null, BrepValidationReport? After = null);

public static partial class BrepOperations
{
    /// <summary>Repairs short edges, two-edge slivers and near-point spline spans on a portable body.</summary>
    /// <param name="record">The input body in portable entity order.</param>
    /// <param name="cancellationToken">Cancels candidate construction or validation.</param>
    /// <returns>The original or repaired record with the candidate's evidence and validation decision.</returns>
    /// <remarks>A candidate is published when full validation finds fewer failures without increasing
    /// any failure class. Surviving entities keep their tolerances and an outward solid must stay outward.
    /// If the kernel finds no certified edit, the input is returned without a full check.</remarks>
    /// <exception cref="ArgumentNullException">The input record is null.</exception>
    /// <exception cref="ArgumentException">The input or output geometry is invalid for record conversion.</exception>
    /// <exception cref="NotSupportedException">A required record representation is unsupported.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static BrepToleranceDefectRepair HealToleranceDefects(BrepRecord record, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var original = BrepConverter.ToKernel(record);
        var candidate = original.CreateToleranceDefectRepair(cancellationToken);
        if (!candidate.Edits.HasChanges)
            return new(record, BrepToleranceDefectRepairStatus.NoCertifiedEdit, candidate.Edits, candidate.FaceSources);

        if (!MeetsToleranceRepairContract(original, candidate.Body, cancellationToken))
            return KeepOriginal(BrepToleranceDefectRepairStatus.ResultContractNotMet);
        var before = original.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken);
        if (before.IsValid)
            return KeepOriginal(BrepToleranceDefectRepairStatus.AlreadyValid, before);
        var after = candidate.Body.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken);
        if (!ValidationFailuresImproved(before, after))
            return KeepOriginal(BrepToleranceDefectRepairStatus.ValidationDidNotImprove, before, after);

        return new(BrepConverter.ToRecordWithRadialUses(candidate.Body), BrepToleranceDefectRepairStatus.Repaired,
            candidate.Edits, candidate.FaceSources, before, after);

        BrepToleranceDefectRepair KeepOriginal(BrepToleranceDefectRepairStatus status,
            BrepValidationReport? input = null, BrepValidationReport? edited = null) =>
            new(record, status, candidate.Edits,
                Array.AsReadOnly(Enumerable.Range(0, record.Faces.Length).Select(index => new BrepFaceId(index)).ToArray()),
                input, edited);
    }
}
