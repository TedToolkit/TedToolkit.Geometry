// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts SolidCore's topology/brep/validation/soundness.rs.

namespace TedToolkit.Geometry;

/// <summary>The full geometry check and, for a manifold solid, its certified signed volume when available.</summary>
/// <param name="Validation">The detailed structural and geometric findings.</param>
/// <param name="IsManifoldSolid">Whether the body meets the manifold solid predicate.</param>
/// <param name="VolumeEnclosure">The signed volume enclosure, if it could be computed for a manifold solid.</param>
public sealed record BrepSoundnessReport(BrepValidationReport Validation, bool IsManifoldSolid, BrepVolumeEnclosure? VolumeEnclosure)
{
    /// <summary>Gets whether the measured body has zero faces.</summary>
    public bool IsFaceless { get; init; }

    /// <summary>Whether the check is valid and any manifold solid has certified positive signed volume.</summary>
    public bool IsSound => IsSoundResult(inputWasManifoldSolid: false);

    /// <summary>Checks whether the measured body is a sound result for the supplied input topology.</summary>
    /// <param name="inputWasManifoldSolid">Whether the operation started from a manifold solid.</param>
    /// <returns>Whether validation passed and the result satisfies the input's solid requirement.</returns>
    /// <remarks>A solid input permits a positive manifold solid or a result with no faces.
    /// Every result that is a manifold solid must have certified positive signed volume, unless a solid input vanished.</remarks>
    public bool IsSoundResult(bool inputWasManifoldSolid)
    {
        var positiveSolid = IsManifoldSolid && VolumeEnclosure?.Sign == BrepVolumeSign.Positive;
        return Validation.IsValid && (inputWasManifoldSolid ? IsFaceless || positiveSolid : !IsManifoldSolid || positiveSolid);
    }
}

public sealed partial class Brep
{
    /// <summary>Checks full geometry and certifies the orientation of a manifold solid by signed volume.</summary>
    /// <param name="cancellationToken">Cancels validation and volume enclosure.</param>
    /// <returns>A report that can also describe open sheets, wires and point bodies.</returns>
    /// <remarks>A manifold solid with an unavailable or undecided volume sign fails the soundness predicate.</remarks>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepSoundnessReport CheckSoundness(CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var validation = CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken);
        var manifold = validation.TopologyIssues.Count == 0 && IsManifoldSolid;
        return new(validation, manifold,
            manifold && TryGetVolumeEnclosureCore(out var enclosure, signOnly: true, cancellationToken) ? enclosure : null)
        {
            IsFaceless = _faces.Length == 0,
        };
    }
}
