// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the rounded rectangular-solid and circular-rim cases in solidcore-ops/src/offset.rs::offset_solid.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    /// <summary>Expands a solid by a normal distance with rounds along its convex edges.</summary>
    /// <param name="body">An outward rectangular solid, a disk-capped right circular cylinder or frustum, a spherical solid with a coaxial circular through-bore, or a symmetric washer with two coaxial 45-degree bore faces.</param>
    /// <param name="distance">The positive expansion distance in model units, at most 1e6. It is also the round radius.</param>
    /// <param name="tolerance">The positive modeling tolerance. When omitted, uses the source tolerance if positive or <see cref="Brep.DefaultTolerance"/>.</param>
    /// <param name="cancellationToken">Cancels validation or boundary construction.</param>
    /// <returns>A new solid with displaced faces and rounded transitions. Boxes use cylindrical edge rounds
    /// and spherical corners. Cylinders, frusta, spherical bores, and washers use toroidal rim bands.</returns>
    /// <remarks>A spherical bore uses two full revolution faces and must remain open after the offset.
    /// The washer branch uses unlabeled annular and revolved faces. The faces, edges, and vertices use nominal tolerances
    /// and carry no mass attributes. Explicit point-defined planes, procedural faces, and native edge-carrier metadata
    /// are outside this branch's supported input.
    /// Both bore types must remain open after the offset.</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="body"/> is <see langword="null"/>.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance or tolerance is outside its supported range.</exception>
    /// <exception cref="ArgumentException">The body is not a valid outward solid.</exception>
    /// <exception cref="NotSupportedException">The boundary is unsupported or a bore requires a topology change.</exception>
    /// <exception cref="BrepOffsetTubeFoldException">The washer ridge tube folds or lacks certified clearance at the axis.</exception>
    /// <exception cref="ArithmeticException">The round radius is below the modeling resolution, or the displacement cannot be represented.</exception>
    /// <exception cref="InvalidOperationException">The expanded faces or rounds cannot be constructed at the modeling tolerance.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static Brep OffsetSolidWithRoundedEdges(Brep body, double distance, double? tolerance = null,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        if (!(distance > 0 && distance <= 1e6))
            throw new ArgumentOutOfRangeException(nameof(distance));
        var reach = tolerance ?? (body.Tolerance > 0 ? body.Tolerance : Brep.DefaultTolerance);
        if (!(reach > 0 && double.IsFinite(reach)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();
        if (!body.IsManifoldSolid)
            throw new ArgumentException("A rounded offset requires a closed solid.", nameof(body));

        Span<int> vertexMasks = stackalloc int[8];
        Span<BrepFaceId> sideFaces = stackalloc BrepFaceId[6];
        if (!TryReadRoundBox(body, new(0), reach, vertexMasks, sideFaces, out _, out _))
            return body.TryOffsetRoundedCappedConic(distance, reach, cancellationToken)
                ?? body.TryOffsetRoundedSphericalBore(distance, reach, cancellationToken)
                ?? body.TryOffsetRoundedWasher(distance, reach, cancellationToken)
                ?? throw new NotSupportedException("Rounded offsets require a rectangular solid, disk-capped circular cylinder or frustum, canonical spherical bore, or symmetric washer with a conical bore.");

        if (distance <= Math.Max(reach, 1e-12))
            throw new ArithmeticException("The round radius is below the modeling resolution.");

        // Rounding the sharp expansion at the expansion distance puts the edge axes and corner centers
        // back on the original edge lines and vertices, giving the normal offset of the source box.
        // This intermediate uses the radius resolution checked above against the requested modeling tolerance.
        var expanded = body.OffsetSolidCore(distance, reach, requireSourceResolution: false, cancellationToken);
        if (expanded.Edges.Length != 12)
            throw new InvalidOperationException("The sharp expansion did not retain the rectangular boundary.");
        Span<BrepEdgeId> edges = stackalloc BrepEdgeId[12];
        for (var index = 0; index < edges.Length; index++)
            edges[index] = new(index);

        cancellationToken.ThrowIfCancellationRequested();
        if (!TryRoundEdges(expanded, edges, distance, out var rounded, reach))
            throw new InvalidOperationException("The expanded box cannot be rounded at the modeling tolerance.");
        cancellationToken.ThrowIfCancellationRequested();
        return rounded.WithTolerance(reach);
    }
}
