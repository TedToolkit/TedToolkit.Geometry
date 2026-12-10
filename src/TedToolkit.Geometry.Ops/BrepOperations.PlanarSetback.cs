// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the single-corner SetbackTooLong case in solidcore-ops/src/blend.rs::refused.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Represents a proved edge-overlap refusal for the requested planar setback.</summary>
/// <param name="Vertex">The corner vertex ID in the input record.</param>
/// <param name="Largest">The inclusive upper overlap limit in model units, after the individual edge margins.</param>
public readonly record struct BrepSetbackTooLongRefusal(BrepVertexId Vertex, double Largest);

public static partial class BrepOperations
{
    /// <summary>Tries to round one rectangular corner with a supplied planar setback.</summary>
    /// <param name="body">The portable source solid, which the operation leaves intact.</param>
    /// <param name="vertex">The corner vertex in the input record.</param>
    /// <param name="rounds">The three distinct incident edges in the input record and their common positive finite round radius in model units.</param>
    /// <param name="setback">The finite positive distance in model units from the vertex to each retained round's near end.</param>
    /// <param name="rounded">The validated solid with explicit radial uses on success, or <see langword="null"/> on refusal.</param>
    /// <param name="refusal">The corner and upper overlap limit when the requested distance exceeds that proved limit.
    /// This is <see langword="null"/> on success or when no such refusal is proved.</param>
    /// <param name="tolerance">The finite positive construction tolerance in model units.</param>
    /// <param name="cancellationToken">Checks for cancellation during preparation and validation and before publishing the outcome.</param>
    /// <returns>True when the round ends, setback fill, and retained faces form a valid closed result.</returns>
    /// <remarks>Supports a single corner of a rectangular solid with unlabelled bare segment edges and held affine planar
    /// faces. The overlap limit uses each selected edge's stored tolerance. A request at the limit can proceed to construction.</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="body"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A vertex ID, edge ID, radius, setback, or tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">The input record fails topology or geometry-definition validation.</exception>
    /// <exception cref="NotSupportedException">A stored representation is unsupported.</exception>
    /// <exception cref="ArithmeticException">A required geometry evaluation exceeds finite precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryRoundPlanarSetback(BrepRecord body, BrepVertexId vertex, ReadOnlySpan<BrepEdgeRound> rounds, double setback,
        [NotNullWhen(true)] out BrepRecord? rounded, out BrepSetbackTooLongRefusal? refusal, double tolerance = 1e-8,
        CancellationToken cancellationToken = default) =>
        TryRoundPlanarSetback(body, vertex, rounds, setback, out rounded, out refusal, out _, tolerance: tolerance,
            cancellationToken: cancellationToken);

    /// <summary>Rounds one rectangular corner with a supplied planar setback and optionally reports its fill faces.</summary>
    /// <param name="body">The portable source solid, which the operation leaves intact.</param>
    /// <param name="vertex">The corner vertex in the input record.</param>
    /// <param name="rounds">The three distinct incident edges in the input record and their common positive finite radius in model units.</param>
    /// <param name="setback">The finite positive distance from the vertex to each retained round's near end, in model units.</param>
    /// <param name="rounded">The validated solid with explicit radial uses on success, or <see langword="null"/> on refusal.</param>
    /// <param name="refusal">The corner and upper overlap limit if the request exceeds that limit, or <see langword="null"/>.</param>
    /// <param name="patchReport">The fill faces in the output record and the input corner when marking is enabled and construction succeeds.
    /// Otherwise <see langword="null"/>.</param>
    /// <param name="markCornerPatches">Whether to report the fill faces. The default is false.</param>
    /// <param name="tolerance">The finite positive construction tolerance in model units.</param>
    /// <param name="cancellationToken">Checks for cancellation during preparation and validation and before publishing the outcome.</param>
    /// <returns>True when the round ends, setback fill, and retained faces form a valid closed result.</returns>
    /// <remarks>Marking reports transient face IDs and has no effect on the portable solid.</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="body"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A vertex ID, edge ID, radius, setback, or tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">The input record fails topology or geometry-definition validation.</exception>
    /// <exception cref="NotSupportedException">A stored representation is unsupported.</exception>
    /// <exception cref="ArithmeticException">A required geometry evaluation exceeds finite precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryRoundPlanarSetback(BrepRecord body, BrepVertexId vertex, ReadOnlySpan<BrepEdgeRound> rounds, double setback,
        [NotNullWhen(true)] out BrepRecord? rounded, out BrepSetbackTooLongRefusal? refusal, out BrepSetbackPatchReport? patchReport,
        bool markCornerPatches = false, double tolerance = 1e-8,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        cancellationToken.ThrowIfCancellationRequested();
        rounded = null;
        refusal = null;
        patchReport = null;
        if (!(setback > 0 && double.IsFinite(setback)))
            throw new ArgumentOutOfRangeException(nameof(setback));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        BrepConverter.ValidateRecord(body);
        if ((uint)vertex.Index >= (uint)body.Vertices.Length)
            throw new ArgumentOutOfRangeException(nameof(vertex));
        foreach (var (id, radius) in rounds)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if ((uint)id.Index >= (uint)body.Edges.Length || !(radius > 0 && double.IsFinite(radius)))
                throw new ArgumentOutOfRangeException(nameof(rounds));
        }

        if (rounds.Length != 3 || body.Vertices.Length != 8 || body.Edges.Length != 12 || body.Faces.Length != 6 ||
            body.Vertices.Any(item => item.MassAttribute is not null) ||
            body.Edges.Any(item => item is not { Curve: SegmentRecord, CurveLabel: null, NativeCarrier: null,
                MassAttribute: null }) ||
            body.Faces.Any(item => item is not { Plane: not null, SurfaceLabel: null, ProceduralBlend: null,
                ScrewSweep: null, NativeScrewSweepProvenance: null, Draft: null }))
            return false;

        var source = BrepConverter.ToKernel(body, validateTopology: true);
        if (!ExactRoundBuilder.TryReadPlanarSetbackOverlapLimit(source, vertex, rounds, tolerance, cancellationToken, out var largest) ||
            !source.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return false;
        cancellationToken.ThrowIfCancellationRequested();
        if (setback > largest)
        {
            refusal = new(vertex, largest);
            return false;
        }

        var accepted = ExactRoundBuilder.TryInsertPlanarSetback(source, vertex, rounds, setback, out var result,
            out var marks, markCornerPatches, tolerance);
        cancellationToken.ThrowIfCancellationRequested();
        if (!accepted || result is null || !result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return false;
        var record = BrepConverter.ToRecordWithRadialUses(result);
        BrepConverter.ValidateRecord(record);
        cancellationToken.ThrowIfCancellationRequested();
        rounded = record;
        patchReport = marks;
        return true;
    }
}
