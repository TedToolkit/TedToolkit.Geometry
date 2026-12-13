// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the rounded rectangular-solid case in solidcore-ops/src/offset.rs::offset_solid.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Expands a portable solid outward by a normal distance, rounding its convex edges.</summary>
    /// <param name="body">An outward rectangular solid, a disk-capped right circular cylinder or frustum, a spherical solid with a coaxial circular through-bore, or a symmetric washer with two coaxial 45-degree bore faces, in record form.</param>
    /// <param name="distance">The positive expansion distance in model units, at most 1e6. It is also the round radius.</param>
    /// <param name="tolerance">The positive modeling tolerance. When omitted, uses the source tolerance if positive or <see cref="Brep.DefaultTolerance"/>.</param>
    /// <param name="cancellationToken">Cancels validation or boundary construction.</param>
    /// <returns>The expanded solid with displaced faces and rounded transitions. Boxes use cylindrical edge rounds
    /// and spherical corners. Cylinders, frusta, spherical bores, and washers use toroidal rim bands.</returns>
    /// <remarks>A spherical bore requires canonical tensor-product charts for the full sphere band and coaxial bore.
    /// The washer branch uses unlabeled annular and revolved faces. The faces, edges, and vertices use nominal tolerances
    /// and carry no mass attributes. Explicit point-defined planes, procedural faces, and native edge-carrier metadata
    /// are outside this branch's supported input.
    /// Both bore types must remain open after the offset.</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="body"/> is <see langword="null"/>.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance or tolerance is outside its supported range.</exception>
    /// <exception cref="ArgumentException">The record contains invalid data or its boundary fails outward-solid validation.</exception>
    /// <exception cref="NotSupportedException">The boundary or its record representation is unsupported or a bore requires a topology change.</exception>
    /// <exception cref="BrepOffsetTubeFoldException">The washer ridge tube folds or lacks certified clearance at the axis.</exception>
    /// <exception cref="ArithmeticException">The round radius is below the modeling resolution, or the displacement cannot be represented.</exception>
    /// <exception cref="InvalidOperationException">The expanded faces or rounds cannot be constructed at the modeling tolerance.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    /// <seealso cref="ExactRoundBuilder.OffsetSolidWithRoundedEdges"/>
    public static BrepRecord OffsetSolidWithRoundedEdges(BrepRecord body, double distance, double? tolerance = null,
        CancellationToken cancellationToken = default) =>
        BrepConverter.ToRecordWithRadialUses(ExactRoundBuilder.OffsetSolidWithRoundedEdges(
            BrepConverter.ToKernel(body), distance, tolerance, cancellationToken));
}
