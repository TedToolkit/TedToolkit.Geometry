// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the separate-end blend resolution diagnostics in solidcore-ops/src/blend.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>A proved geometric reason why a chamfer cannot complete its run-out.</summary>
public abstract record BrepBlendRunOutRefusal
{
    /// <summary>The original opening limits the chamfer to a verified smaller setback.</summary>
    /// <param name="Details">The original limiting edge and a usable same-record retry.</param>
    public sealed record SeparateEndChamferFit(BrepSeparateEndChamferFitRefusal Details) : BrepBlendRunOutRefusal;

    /// <summary>The original opening leaves a chamfer section below the source resolution.</summary>
    /// <param name="Edge">The limiting edge in the original record.</param>
    /// <param name="SectionSize">The measured physical section width, in model units.</param>
    /// <param name="Tolerance">The actual source resolution, in model units.</param>
    public sealed record ChamferSectionBelowResolution(BrepEdgeId Edge, double SectionSize, double Tolerance) : BrepBlendRunOutRefusal;

    /// <summary>Two selected chamfer bands overlap on the land between distinct openings in a planar face.</summary>
    /// <param name="FirstEdge">The first selected edge.</param>
    /// <param name="SecondEdge">The other selected edge.</param>
    /// <param name="SharedFace">The original face supporting the contact.</param>
    /// <param name="At">A witness in the retained part of the shared face.</param>
    /// <param name="ContactSetback">The equal setback at first contact, in model units.</param>
    public sealed record BandsOverlap(BrepEdgeId FirstEdge, BrepEdgeId SecondEdge, BrepFaceId SharedFace,
        Coordinate3 At, double ContactSetback) : BrepBlendRunOutRefusal;
}

public static partial class BrepOperations
{
    /// <summary>Tries to construct a run-out and reports a proved chamfer limitation.</summary>
    /// <param name="body">The original portable solid.</param>
    /// <param name="edges">The selected guide edge IDs in the original record.</param>
    /// <param name="kind">The shared blend family.</param>
    /// <param name="sizes">One positive section size per selected edge.</param>
    /// <param name="result">The completed, validated result on success.</param>
    /// <param name="createdFaces">The new faces in result record order.</param>
    /// <param name="refusal">The proved chamfer limitation on refusal, or null when none applies.</param>
    /// <param name="cancellationToken">Cancels construction, measurement and verification.</param>
    /// <returns>True when the ordinary operation constructs the complete run-out.</returns>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentException">The source cannot be converted into a valid B-rep.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A guide ID is outside the source record.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryBlendRunOutWithDiagnostics(BrepRecord body, ReadOnlySpan<BrepEdgeId> edges, BrepBlendRunOutKind kind,
        ReadOnlySpan<double> sizes, [NotNullWhen(true)] out BrepRecord? result, out ImmutableArray<BrepFaceId> createdFaces,
        out BrepBlendRunOutRefusal? refusal, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        cancellationToken.ThrowIfCancellationRequested();
        refusal = null;
        var source = BrepConverter.ToKernel(body, validateTopology: true);
        if (TryBlendRunOutCore(body, source, edges, kind, sizes, out result, out createdFaces, readChamferFit: true,
                out var fit, cancellationToken))
            return true;
        if (kind == BrepBlendRunOutKind.Chamfer && IsSingleRunOutSolid(source) && edges is [var first, var second] &&
            sizes is [var width, var other] && width == other &&
            source.TryReadPostFootSectionResolution(new(first, width), new(second, width), kind,
                Math.Min(5e-7, source.Tolerance / 20), cancellationToken, out var resolution))
            refusal = new BrepBlendRunOutRefusal.ChamferSectionBelowResolution(resolution.Edge, resolution.PhysicalWidth, resolution.Zone);
        else if (fit is { } limit)
            refusal = new BrepBlendRunOutRefusal.SeparateEndChamferFit(limit);
        else if (kind == BrepBlendRunOutKind.Chamfer && edges is [var a, var b] && sizes is [var size, var otherSize] &&
            size == otherSize && IsSingleRunOutSolid(source) &&
            source.TryReadOpposingChamferOverlap(a, b, size, cancellationToken, out var contact))
            refusal = new BrepBlendRunOutRefusal.BandsOverlap(a, b, contact.Face,
                new(contact.At.X, contact.At.Y, contact.At.Z), contact.Fit);
        cancellationToken.ThrowIfCancellationRequested();
        return false;
    }

    private static BrepSelectedRoundRefusal.RoundTooSmall? TryReadPostFootRoundBelowResolution(BrepRecord body,
        ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken token)
    {
        if (!IsPostFootSeparateEndSelection(body, rounds, token))
            return null;
        try
        {
            body.ValidateTopology(requireMatchingTrimParameters: true);
            var source = BrepConverter.ToKernel(body, validateTopology: true);
            if (!IsSingleRunOutSolid(source) || !source.TryReadPostFootSectionResolution(rounds[0], rounds[1], BrepBlendRunOutKind.Round,
                    Math.Min(5e-7, source.Tolerance / 20), token, out var resolution) || resolution.RoundRefusal is not { } details)
                return null;
            return new(details);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }
}
