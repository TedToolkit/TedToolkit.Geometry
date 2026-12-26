// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts kernel-solidcore/src/backend/tsplines.rs::tspline_sheet,
// tspline.rs::tspline_sheet and surfaces.rs::tensor_sheet.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Builds an exact spline sheet from a T-spline cage.</summary>
    /// <param name="cage">The authored surface, including its frame and rational weights.</param>
    /// <param name="oneFace">Try to extend partial lines to make one tensor chart.
    /// Set to false to retain the local elements of an irregular mesh.</param>
    /// <param name="tolerance">The finite nonnegative model tolerance. The default is one
    /// millionth of the corner bounding box diagonal, with a minimum of 1e-5.</param>
    /// <param name="cancellationToken">Cancels construction between processing stages.</param>
    /// <returns>A sheet whose natural face orientation follows the U derivative crossed with the V derivative.</returns>
    /// <remarks>A regular mesh always supplies one clamped tensor face in the original active chart.
    /// When a cage cannot be made regular, its local polynomial or rational elements supply
    /// separate faces sharing the same boundary edges. The operation retains planar spline supports.</remarks>
    /// <exception cref="ArgumentNullException">The cage is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The supplied tolerance is negative or nonfinite.</exception>
    /// <exception cref="NotSupportedException">The mesh or its boundary cannot be represented as a continuous sheet.</exception>
    /// <exception cref="ArithmeticException">The homogeneous controls or their projection exceed the finite range.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static Brep CreateTSplineSheet(TSplineSurface3d cage, bool oneFace = true, double? tolerance = null,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(cage);
        if (tolerance is { } supplied && !(supplied >= 0 && double.IsFinite(supplied)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        cancellationToken.ThrowIfCancellationRequested();
        var chart = oneFace ? cage.AsOneTensor() : cage;
        cancellationToken.ThrowIfCancellationRequested();
        if (!chart.IsRegular)
            return CreateLocalTSplineSheet(chart, tolerance, cancellationToken);

        // Clamp only after the exterior grid lines have been restored. The
        // authored frame controls participate in the boundary isocurves.
        var tensor = chart.ToTensor();
        var patch = tensor.Extract(tensor.ActiveSurfaceBounds);
        cancellationToken.ThrowIfCancellationRequested();
        var sheet = CreateSurfaceSheet(patch, tolerance: tolerance ?? CornerTolerance(patch));
        cancellationToken.ThrowIfCancellationRequested();
        return sheet;

        static double CornerTolerance(BSplineSurface patch)
        {
            var controls = patch.ControlPoints;
            var nv = patch.ControlPointCountV;
            var box = Bounds3d.Empty.Include(controls[0]).Include(controls[^nv]).Include(controls[^1]).Include(controls[nv - 1]);
            return Math.Max(Brep.DefaultTolerance, box.Size.Length * 1e-6);
        }
    }
}
