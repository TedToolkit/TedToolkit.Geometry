// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts geom/krawczyk.rs::krawczyk_region used by the far tangent-rib certificate.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    // The tangent-rib certificate uses the root box and its separate enclosing
    // region. Its upstream test requires strict containment of the image. It
    // does not add the weighted contraction test used by some managed callers.
    private static bool TryEncloseNativeCuspRibRoot(ReadOnlySpan<double> center, ReadOnlySpan<double> inverse,
        RootEnclosure value, RootEnclosure jacobian, Span<RoundedInterval> root, Span<RoundedInterval> region)
    {
        const int size = 3;
        const int tries = 8;
        const double paddingFactor = 1e-12;
        Span<RoundedInterval> at = [center[0], center[1], center[2]];
        Span<RoundedInterval> residual = stackalloc RoundedInterval[size];
        Span<RoundedInterval> derivatives = stackalloc RoundedInterval[size * size];
        Span<RoundedInterval> contraction = stackalloc RoundedInterval[size * size];
        Span<double> radii = stackalloc double[size];
        if (!value(at, residual))
            return false;
        for (var i = 0; i < size; i++)
        {
            RoundedInterval correction = 0;
            for (var j = 0; j < size; j++)
                correction += inverse[i * size + j] * residual[j];
            radii[i] = Math.BitIncrement(2 * correction.Magnitude + paddingFactor * (1 + Math.Abs(center[i])));
        }

        for (var iteration = 0; iteration < tries; iteration++)
        {
            for (var i = 0; i < size; i++)
            {
                if (!double.IsFinite(radii[i]))
                    return false;
                region[i] = new(center[i] - radii[i], center[i] + radii[i]);
            }
            if (!jacobian(region, derivatives))
                return false;
            KrawczykRootSolver.GetContraction(inverse, derivatives, size, contraction);
            KrawczykRootSolver.ComputeImage(center, inverse, residual, contraction, region, root);
            if (KrawczykRootSolver.IsStrictlyInside(root, region))
                return true;
            for (var i = 0; i < size; i++)
            {
                var reach = Math.Max(Math.Abs(root[i].Low - center[i]), Math.Abs(root[i].High - center[i]));
                radii[i] = Math.BitIncrement(1.5 * Math.Max(reach, radii[i]) + paddingFactor * (1 + Math.Abs(center[i])));
            }
        }
        return false;
    }
}
