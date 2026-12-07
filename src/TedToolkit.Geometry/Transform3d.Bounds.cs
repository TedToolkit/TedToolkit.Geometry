// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmTransform::EvaluateBoundingBoxSimple, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public readonly partial record struct Transform3d
{
    /// <summary>Evaluates project-space axis-aligned and oriented bounds using SMLib's affine box rules.</summary>
    /// <param name="parameterBounds">The input extent in parameter space.</param>
    /// <param name="parameterBasis">The source directions for the oriented output. Omit to use XYZ.</param>
    /// <remarks>
    /// Only the directions of <paramref name="parameterBasis"/> participate. The aligned path
    /// uses SMLib's reciprocal-length interval scaling and signed permutation. A finite extent
    /// with an oblique basis is evaluated at its eight corners. An unbounded extent with an
    /// oblique basis yields fully unbounded outputs, with XYZ as the oriented output basis.
    /// </remarks>
    public (Bounds3d AxisAligned, PseudoBox3d Oriented) EvaluateBounds(
        Bounds3d parameterBounds, PseudoBox3d? parameterBasis = null)
    {
        var source = parameterBasis.GetValueOrDefault();
        var (first, second, third) = source.Basis;
        // A singular transformed basis leaves the originally supplied directions in place.
        source.TryWithBasis(Transform(first), Transform(second), Transform(third), out var oriented);
        oriented = oriented.Clear();

        if (PseudoBox3d.Empty.TryGetBasisAlignment(source, out var alignment))
        {
            var intervals = new Bounds3d(MapAlignedInterval(parameterBounds.X, XAxis),
                MapAlignedInterval(parameterBounds.Y, YAxis), MapAlignedInterval(parameterBounds.Z, ZAxis));
            oriented = oriented.WithIntervals(intervals.RemapSignedAxes(alignment));
            return (oriented.GetAxisAlignedBounds(), oriented);
        }

        if (!parameterBounds.IsBounded)
            return (Bounds3d.Unbounded, PseudoBox3d.Empty.WithUnboundedIntervals());

        var aligned = Bounds3d.Empty;
        for (var corner = 0; corner < 8; corner++)
        {
            var world = Transform(parameterBounds.Evaluate(corner >> 2, (corner >> 1) & 1, corner & 1));
            aligned = aligned.Include(world);
            oriented = oriented.Include(world);
        }
        return (aligned, oriented);
    }

    private ParameterInterval MapAlignedInterval(ParameterInterval interval, Vector3d axis) =>
        interval.Scale(1 / Math.Sqrt(axis.LengthSquared)).Translate(WRow.Vector.Dot(axis));
}
