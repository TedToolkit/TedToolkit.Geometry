// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the equal-setback straight chamfer and bridge cut refusal in SolidCore WR-696.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Chamfers one open edge with equal setbacks on its two supports.</summary>
    /// <param name="body">The source manifold solid or an open sheet with a qualifying shared ruling.</param>
    /// <param name="edge">The selected edge in the source record.</param>
    /// <param name="setback">The finite positive setback on each support in model units.</param>
    /// <param name="chamfered">The validated portable result on success.</param>
    /// <param name="chamferFace">The new chamfer face in the result on success.</param>
    /// <param name="refusal">The cut-through diagnosis and verified retry setback for a proved bridge, otherwise null.</param>
    /// <param name="cancellationToken">Cancels construction and verification.</param>
    /// <returns>True when the chamfer fits and the result survives strict record validation.</returns>
    /// <remarks>An open sheet can chamfer the shared ruling of two orthogonal rectangular walls that end at open boundaries.</remarks>
    /// <exception cref="ArgumentNullException">The source is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID or setback is invalid.</exception>
    /// <exception cref="ArgumentException">The source record cannot be converted into a valid B-rep.</exception>
    /// <exception cref="NotSupportedException">The source record contains unsupported geometry.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryChamferOpenEdge(BrepRecord body, BrepEdgeId edge, double setback,
        [NotNullWhen(true)] out BrepRecord? chamfered, out BrepFaceId chamferFace, out BrepChamferCutsThePartRefusal? refusal,
        CancellationToken cancellationToken = default)
    {
        chamfered = null;
        chamferFace = default;
        var stock = ReadOpenChamferStock(body, edge, setback, cancellationToken);
        if (!ExactRoundBuilder.TryInsertOpenChamfer(stock, edge, setback, out var candidate, out var face, out refusal,
                cancellationToken: cancellationToken))
            return false;
        return TryPublishOpenChamfer(stock, candidate, face, cancellationToken, out chamfered, out chamferFace);
    }

    /// <summary>Chamfers one open edge and reports a proved geometric refusal.</summary>
    /// <param name="body">The source manifold solid or qualifying open sheet.</param>
    /// <param name="edge">The selected edge in the source record.</param>
    /// <param name="setback">The finite positive distance along both incident supports.</param>
    /// <param name="chamfered">The validated portable result on success.</param>
    /// <param name="chamferFace">The new bevel face on success.</param>
    /// <param name="refusal">The geometric refusal when it can be proved.</param>
    /// <param name="cancellationToken">Cancels construction and verification.</param>
    /// <returns>True when the chamfer builds and survives strict record validation.</returns>
    /// <exception cref="ArgumentNullException">The source is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID or setback is invalid.</exception>
    /// <exception cref="ArgumentException">The source record cannot be converted into a valid B-rep.</exception>
    /// <exception cref="NotSupportedException">The source record contains unsupported geometry.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryChamferOpenEdgeWithRefusal(BrepRecord body, BrepEdgeId edge, double setback,
        [NotNullWhen(true)] out BrepRecord? chamfered, out BrepFaceId chamferFace, out BrepOpenChamferRefusal? refusal,
        CancellationToken cancellationToken = default)
    {
        chamfered = null;
        chamferFace = default;
        var stock = ReadOpenChamferStock(body, edge, setback, cancellationToken);
        if (ExactRoundBuilder.TryInsertOpenChamferWithRefusal(stock, edge, setback, out var candidate, out var face, out refusal,
                cancellationToken: cancellationToken))
            return TryPublishOpenChamfer(stock, candidate, face, cancellationToken, out chamfered, out chamferFace);

        if (refusal is BrepOpenChamferRefusal.RailLeavesFace { RetrySetback: { } retry } width &&
            (!ExactRoundBuilder.TryInsertOpenChamfer(stock, edge, retry, out var fitted, out var retryFace, out _,
                cancellationToken: cancellationToken) || !TryPublishOpenChamfer(stock, fitted, retryFace, cancellationToken, out _, out _)))
            refusal = width with { RetrySetback = null };
        return false;
    }

    /// <summary>Chamfers one edge with its dimensions measured from a named support.</summary>
    /// <param name="body">The source rectangular box, qualifying open sheet, or two-cap circular solid.</param>
    /// <param name="request">The edge, incident first support, and setbacks.</param>
    /// <param name="chamfered">The validated portable result on success.</param>
    /// <param name="chamferFace">The new bevel face on success.</param>
    /// <param name="cancellationToken">Cancels construction and verification.</param>
    /// <returns>True when both setbacks fit and the result survives strict exchange.</returns>
    /// <exception cref="ArgumentNullException">The record or request size is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The edge or face ID is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryChamferOpenEdge(BrepRecord body, BrepChamferRequest request,
        [NotNullWhen(true)] out BrepRecord? chamfered, out BrepFaceId chamferFace, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        ArgumentNullException.ThrowIfNull(request.Size);
        cancellationToken.ThrowIfCancellationRequested();
        var stock = ReadOpenChamferStock(body, request.Edge);
        return TryPublishNamedOpenChamfer(stock, request, cancellationToken, out chamfered, out chamferFace, allowCircularAngle: true);
    }

    /// <summary>Chamfers a named edge and reports an angle that reaches or passes its proved opposite support.</summary>
    /// <param name="body">The source rectangular box, qualifying open sheet, or two-cap circular solid.</param>
    /// <param name="request">The edge, incident first support, and requested dimensions.</param>
    /// <param name="chamfered">The validated portable result on success.</param>
    /// <param name="chamferFace">The new bevel face on success.</param>
    /// <param name="refusal">The exclusive angle bound when the proved support wedge refuses the requested angle.</param>
    /// <param name="cancellationToken">Cancels construction and verification.</param>
    /// <returns>True when the chamfer builds and survives strict exchange.</returns>
    /// <exception cref="ArgumentNullException">The record or request size is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The edge or face ID is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryChamferOpenEdgeWithRefusal(BrepRecord body, BrepChamferRequest request,
        [NotNullWhen(true)] out BrepRecord? chamfered, out BrepFaceId chamferFace, out BrepChamferAngleTooLargeRefusal? refusal,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        ArgumentNullException.ThrowIfNull(request.Size);
        cancellationToken.ThrowIfCancellationRequested();
        chamfered = null;
        chamferFace = default;
        var stock = ReadOpenChamferStock(body, request.Edge);
        return ExactRoundBuilder.TryInsertOpenChamferWithRefusal(stock, request.Edge, request.FirstSupport, request.Size,
                out var candidate, out var face, out refusal, cancellationToken: cancellationToken) &&
            TryPublishOpenChamfer(stock, candidate, face, cancellationToken, out chamfered, out chamferFace);
    }

    /// <summary>Chamfers one open edge with the first setback along the support most directly facing a direction.</summary>
    /// <param name="body">The source rectangular box or qualifying open sheet.</param>
    /// <param name="edge">The selected edge in the source record.</param>
    /// <param name="facing">The finite nonzero direction compared with both outward support normals at the edge midpoint.</param>
    /// <param name="size">The setbacks measured in first-support order.</param>
    /// <param name="chamfered">The validated portable result on success.</param>
    /// <param name="chamferFace">The new bevel face on success.</param>
    /// <param name="cancellationToken">Cancels construction and verification.</param>
    /// <returns>True when the supports determine a usable order and the chamfer survives strict exchange.</returns>
    /// <remarks>When both normals face the direction equally, the forward material-side use sets the first support of a solid box.
    /// Equal setbacks give the same result on either support of an open sheet.</remarks>
    /// <exception cref="ArgumentNullException">The record or size is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID or facing direction is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryChamferOpenEdgeFacing(BrepRecord body, BrepEdgeId edge, Vector3d facing, ChamferSize size,
        [NotNullWhen(true)] out BrepRecord? chamfered, out BrepFaceId chamferFace, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        ArgumentNullException.ThrowIfNull(size);
        cancellationToken.ThrowIfCancellationRequested();
        if (!facing.IsFinite || facing == default)
            throw new ArgumentOutOfRangeException(nameof(facing));
        chamfered = null;
        chamferFace = default;
        var stock = ReadOpenChamferStock(body, edge);
        if (!stock.TryGetChamferSupports(edge, out var supports))
            return false;
        var first = supports.FirstOutwardNormal.Dot(facing);
        var second = supports.SecondOutwardNormal.Dot(facing);
        if (!(double.IsFinite(first) && double.IsFinite(second)))
            return false;
        var support = second > first ? supports.Second : supports.First;
        if (first == second && size.KnifeOffset is null && !TryReadFacingChamferTie(stock, edge, out support))
            return false;
        return TryPublishNamedOpenChamfer(stock, new(edge, support, size), cancellationToken, out chamfered, out chamferFace);
    }

    private static bool TryReadFacingChamferTie(Brep stock, BrepEdgeId edge, out BrepFaceId support)
    {
        support = default;
        if (!stock.IsManifoldSolid || stock.GetRadialEdgeUses(edge) is not [var a, var b] ||
            !stock.TryReadRadialFaceSides(a.Face, b.Face, out var materialA, out var materialB, requireMaterial: true))
            return false;
        // SolidCore's blend edge use follows the original edge in its material shell.
        var reversedA = a.IsUpper ^ materialA.IsReversed;
        var reversedB = b.IsUpper ^ materialB.IsReversed;
        if (reversedA == reversedB)
            return false;
        support = reversedA ? b.Face : a.Face;
        return true;
    }

    private static Brep ReadOpenChamferStock(BrepRecord body, BrepEdgeId edge, double setback, CancellationToken cancellationToken)
    {
        ArgumentNullException.ThrowIfNull(body);
        cancellationToken.ThrowIfCancellationRequested();
        if (!(setback > 0 && double.IsFinite(setback)))
            throw new ArgumentOutOfRangeException(nameof(setback));
        return ReadOpenChamferStock(body, edge);
    }

    private static Brep ReadOpenChamferStock(BrepRecord body, BrepEdgeId edge)
    {
        BrepConverter.ValidateRecord(body);
        if ((uint)edge.Index >= (uint)body.Edges.Length)
            throw new ArgumentOutOfRangeException(nameof(edge));
        return BrepConverter.ToKernel(body, validateTopology: true);
    }

    private static bool TryPublishNamedOpenChamfer(Brep stock, BrepChamferRequest request, CancellationToken cancellationToken,
        [NotNullWhen(true)] out BrepRecord? chamfered, out BrepFaceId chamferFace, bool allowCircularAngle = false)
    {
        chamfered = null;
        chamferFace = default;
        return ExactRoundBuilder.TryInsertNamedOpenChamfer(stock, request.Edge, request.FirstSupport, request.Size,
                out var candidate, out var face, 1e-8, cancellationToken, allowCircularAngle) &&
            TryPublishOpenChamfer(stock, candidate, face, cancellationToken, out chamfered, out chamferFace);
    }

    private static bool TryPublishOpenChamfer(Brep stock, Brep candidate, BrepFaceId face, CancellationToken cancellationToken,
        [NotNullWhen(true)] out BrepRecord? chamfered, out BrepFaceId chamferFace)
    {
        chamfered = null;
        chamferFace = default;
        try
        {
            var record = BrepConverter.ToRecordWithRadialUses(candidate);
            record.ValidateTopology(requireMatchingTrimParameters: true);
            var restored = BrepConverter.ToKernel(record, validateTopology: true);
            if (!restored.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return false;
            var validBoundary = stock.IsManifoldSolid
                ? restored.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward && restored.GetMaterialCensus() == (1, 0)
                : !restored.IsManifoldSolid && restored.GetMaterialCensus() == (0, 0) && restored.Shells.Length == stock.Shells.Length;
            if (!validBoundary)
                return false;

            cancellationToken.ThrowIfCancellationRequested();
            chamfered = record;
            chamferFace = face;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException or InvalidOperationException)
        {
            return false;
        }
    }
}
