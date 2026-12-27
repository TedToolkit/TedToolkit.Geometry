// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts kernel-solidcore/src/surface_extend.rs::law_strip, sewn_to and law.

namespace TedToolkit.Geometry;

/// <summary>A single ruled strip sewn to the edge from which it was generated.</summary>
/// <param name="Body">The resulting oriented open sheet.</param>
/// <param name="KeptFace">The original face in the result.</param>
/// <param name="GeneratedFace">The new strip made from the selected edge.</param>
/// <param name="Seam">The selected edge, now shared by the two faces at the same ID.</param>
public sealed record BrepSheetStripExtension(Brep Body, BrepFaceId KeptFace, BrepFaceId GeneratedFace, BrepEdgeId Seam);

public sealed partial class Brep
{
    /// <summary>Extends a free edge of a rectangular spline sheet by a translated strip.</summary>
    /// <param name="edge">One complete outer side of the sheet.</param>
    /// <param name="distance">A positive ruling length below one million model units.</param>
    /// <param name="radians">Signed tilt from the outward tangent toward the primary face normal, up to a right angle.</param>
    /// <param name="cancellationToken">Cancels the operation before construction or during validation.</param>
    /// <returns>The sewn sheet and the retained face, generated strip and common edge.</returns>
    /// <remarks>The sheet must have a single authored clamped spline chart, four distinct corners
    /// and four free edges. The rulings must admit one translation at the model scale.
    /// The original face and the strip retain independent UV charts.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge, distance or angle is invalid.</exception>
    /// <exception cref="NotSupportedException">The selection needs another strip construction or cannot sew at the picked edge alone.</exception>
    /// <exception cref="ArithmeticException">The strip cannot be evaluated or its far edge folds.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepSheetStripExtension ExtendSheetByTranslatedStrip(BrepEdgeId edge, double distance, double radians,
        CancellationToken cancellationToken = default) =>
        ExtendSheetStripCore(edge, distance, radians, translatedOnly: true, cancellationToken);
}
