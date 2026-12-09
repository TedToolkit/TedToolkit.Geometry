// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the curved setback refusals in blend/fillet_executive/session/edge_refusals.rs.

using System.Diagnostics.CodeAnalysis;
using System.Text.Json.Serialization;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Represents a diagnosed rail or support-face limit at a curved setback corner.</summary>
/// <param name="Vertex">The corner vertex ID in the input record.</param>
/// <param name="Limit">The restriction, with the limiting edge ID and any affected support face ID in the input record.
/// The distance is in model units.</param>
public readonly record struct BrepCurvedSetbackRefusal(BrepVertexId Vertex, CurvedSetbackLimit Limit)
{
    /// <summary>Gets the corner's stored input point for a reported lower setback limit, in model units.</summary>
    /// <value><see langword="null"/> when the refusal does not report a lower limit.</value>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public Coordinate3? CornerPoint { get; init; }

    /// <summary>Gets whether the reported lower limit is backed by a verified construction.</summary>
    /// <value><see langword="false"/> when the distance only passes a local test, or <see langword="null"/>
    /// when the refusal does not report a lower limit.</value>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public bool? BuildsAtLimit { get; init; }
}

public static partial class BrepOperations
{
    /// <summary>Tries to round one curved corner at a specified setback distance.</summary>
    /// <param name="body">The portable source solid, which the operation leaves intact.</param>
    /// <param name="vertex">The corner vertex ID in the input record.</param>
    /// <param name="rounds">The three distinct incident guide edges in the input record and their finite positive radii in model units.</param>
    /// <param name="setback">The finite positive distance in model units along each original guide from the corner.</param>
    /// <param name="rounded">The validated solid with explicit radial uses on success, or <see langword="null"/> on refusal.</param>
    /// <param name="refusal">The corner and a proved <see cref="CurvedSetbackLimitKind.PastRails"/> restriction, a
    /// <see cref="CurvedSetbackLimitKind.SpringLeaves"/> or <see cref="CurvedSetbackLimitKind.PieceHoldsEdge"/> restriction
    /// with a certified shorter station, a local <see cref="CurvedSetbackLimitKind.RailsCross"/> lower bound, or a
    /// <see cref="CurvedSetbackLimitKind.ConcaveFill"/> distance backed by a validated solid.
    /// This is <see langword="null"/> on success or when no such restriction is available.</param>
    /// <param name="tolerance">The finite positive construction tolerance in model units, up to 1000.</param>
    /// <param name="cancellationToken">Checks for cancellation before processing, between curvature trials, during full validation,
    /// and before publishing the outcome.</param>
    /// <returns>True when the chosen guide stations and the curved fill produce a valid solid.</returns>
    /// <remarks>The selection must contain all three edges incident to the corner. The reported upper rail limit may be
    /// zero. A positive reported distance can be used for retry, subject to other geometry restrictions.
    /// A rails-crossing lower bound describes only the local rail test.</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="body"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A vertex ID, edge ID, radius, setback, or tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">A record fails topology or geometry-definition validation.</exception>
    /// <exception cref="NotSupportedException">A stored representation is unsupported.</exception>
    /// <exception cref="ArithmeticException">A required geometry evaluation exceeds finite precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryRoundCurvedSetback(BrepRecord body, BrepVertexId vertex, ReadOnlySpan<BrepEdgeRound> rounds, double setback,
        [NotNullWhen(true)] out BrepRecord? rounded, out BrepCurvedSetbackRefusal? refusal, double tolerance = 1e-8,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        cancellationToken.ThrowIfCancellationRequested();
        rounded = null;
        refusal = null;
        if (!(setback > 0 && double.IsFinite(setback)))
            throw new ArgumentOutOfRangeException(nameof(setback));
        if (!(tolerance > 0 && tolerance <= SurfaceParameterCurves.MaximumTolerance))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        BrepConverter.ValidateRecord(body);
        if ((uint)vertex.Index >= (uint)body.Vertices.Length)
            throw new ArgumentOutOfRangeException(nameof(vertex));
        foreach (var (edge, radius) in rounds)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if ((uint)edge.Index >= (uint)body.Edges.Length || !(radius > 0 && double.IsFinite(radius)))
                throw new ArgumentOutOfRangeException(nameof(rounds));
        }

        if (!HasCompleteCurvedSetbackSelection(body, vertex, rounds, cancellationToken))
            return false;

        var source = BrepConverter.ToKernel(body, validateTopology: true);
        if (!source.IsManifoldSolid || !source.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return false;

        cancellationToken.ThrowIfCancellationRequested();
        var accepted = ExactRoundBuilder.TryInsertCurvedSetbackWithRailPriority(source, vertex, rounds, setback,
            out var result, out var limit, tolerance, ValidateCurvedSetbackCandidate, cancellationToken);
        cancellationToken.ThrowIfCancellationRequested();
        if (!accepted)
        {
            if (limit is { Face: null } lower &&
                (lower is { Kind: CurvedSetbackLimitKind.RailsCross, Edge: not null } or
                    { Kind: CurvedSetbackLimitKind.ConcaveFill, Edge: null }) &&
                double.IsFinite(lower.Distance) && lower.Distance > setback)
                refusal = new(vertex, lower)
                {
                    CornerPoint = body.Vertices[vertex.Index].Point,
                    BuildsAtLimit = lower.Kind == CurvedSetbackLimitKind.ConcaveFill,
                };
            else if (limit is { } restriction &&
                (restriction.Kind == CurvedSetbackLimitKind.PastRails ||
                    restriction is { Kind: CurvedSetbackLimitKind.SpringLeaves or CurvedSetbackLimitKind.PieceHoldsEdge,
                        Edge: not null, Face: not null, Distance: > 0 } && restriction.Distance < setback))
                refusal = new(vertex, restriction);
            return false;
        }

        return TryExportCurvedSetback(result, cancellationToken, out rounded);
    }

    private static bool ValidateCurvedSetbackCandidate(Brep candidate, CancellationToken cancellationToken)
    {
        try
        {
            if (!TryExportCurvedSetback(candidate, cancellationToken, out var record))
                return false;
            var decoded = BrepConverter.ToKernel(record, validateTopology: true);
            return decoded.IsManifoldSolid &&
                decoded.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid;
        }
        catch (Exception error) when (error is ArgumentException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryExportCurvedSetback(Brep? candidate, CancellationToken cancellationToken,
        [NotNullWhen(true)] out BrepRecord? record)
    {
        record = null;
        cancellationToken.ThrowIfCancellationRequested();
        if (candidate is not { IsManifoldSolid: true } ||
            !candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return false;
        var exported = BrepConverter.ToRecordWithRadialUses(candidate);
        BrepConverter.ValidateRecord(exported);
        cancellationToken.ThrowIfCancellationRequested();
        record = exported;
        return true;
    }

    private static bool HasCompleteCurvedSetbackSelection(BrepRecord body, BrepVertexId vertex, ReadOnlySpan<BrepEdgeRound> rounds,
        CancellationToken cancellationToken)
    {
        if (rounds.Length != 3 || rounds[0].Edge == rounds[1].Edge ||
            rounds[0].Edge == rounds[2].Edge || rounds[1].Edge == rounds[2].Edge)
            return false;
        foreach (var (edge, _) in rounds)
        {
            var guide = body.Edges[edge.Index];
            if ((guide.StartVertex == vertex.Index) == (guide.EndVertex == vertex.Index))
                return false;
        }

        var incident = 0;
        foreach (var edge in body.Edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if ((edge.StartVertex == vertex.Index || edge.EndVertex == vertex.Index) && ++incident > rounds.Length)
                return false;
        }
        return incident == rounds.Length;
    }
}
