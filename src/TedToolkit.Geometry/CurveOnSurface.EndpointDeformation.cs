// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the surface-preserving branch of SmCurve::DeformToEndPointTargets, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class CurveOnSurface
{
    /// <summary>Deforms the UV spline to move its endpoints toward model-space targets on the supporting surface.</summary>
    /// <param name="start">An optional finite model-space target associated with the start.</param>
    /// <param name="end">An optional finite model-space target associated with the end.</param>
    /// <param name="reverseTargets">Swaps the endpoint assignments after the targets are projected.</param>
    /// <returns>A trace on the same surface and clipping rectangle, or this instance when no targets are supplied.</returns>
    /// <remarks>
    /// Targets are projected within the clipping rectangle. Each projection uses the corresponding original UV
    /// endpoint as its seed, with a bounded closest-point search as a fallback. The UV edit retains its
    /// endpoint tangent directions and parameter domain.
    /// </remarks>
    /// <exception cref="ArgumentException">A target position is nonfinite.</exception>
    /// <exception cref="ArithmeticException">A target cannot be projected or the UV edit exceeds double precision.</exception>
    public CurveOnSurface DeformEndpointsOnSurface(Point3d? start = null, Point3d? end = null, bool reverseTargets = false)
    {
        if (start is null && end is null)
            return this;
        if (start is { IsFinite: false })
            throw new ArgumentException("The endpoint target must be finite.", nameof(start));
        if (end is { IsFinite: false })
            throw new ArgumentException("The endpoint target must be finite.", nameof(end));

        var first = Project(start, DomainStart, SplineKnotSide.Right);
        var last = Project(end, DomainEnd, SplineKnotSide.Left);
        if (reverseTargets)
            (first, last) = (last, first);
        return new(Surface, ParameterCurve.DeformEndpoints(first, last), SurfaceDomain, _continueEndSpans, _useStoredUv);

        CurveEndpointTarget Project(Point3d? position, double parameter, SplineKnotSide side)
        {
            if (position is not { } target)
                return default;

            var seed = EvaluateUv(parameter, side);
            if (!Surface.TryDropPointFromSeed(target, SurfaceDomain, seed, out var drop) &&
                !Surface.TryDropPoint(target, out drop, SurfaceDomain, preferredParameters: seed))
                throw new ArithmeticException("The endpoint target could not be projected onto the supporting surface.");
            return new(Position: new Point3d(drop.Parameters.X, drop.Parameters.Y, 0));
        }
    }
}
