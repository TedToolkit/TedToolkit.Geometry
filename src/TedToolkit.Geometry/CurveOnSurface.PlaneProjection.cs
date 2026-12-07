// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmCrvOnSurf::CreatePlaneProjection in USD BRep v1.0.2. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class CurveOnSurface
{
    /// <summary>Lifts the trace to a spatial spline and projects that spline onto a plane.</summary>
    /// <param name="projection">The target plane and the parallel projection direction or perspective eye.</param>
    /// <param name="liftTolerance">The finite positive model-space fitting tolerance before projection.</param>
    /// <param name="projected">The projected homogeneous spline, or null on failure.</param>
    /// <returns>Whether the lift and homogeneous projection could construct a curve.</returns>
    /// <remarks>
    /// The output uses the lifted spline's knots and parameterization. The tolerance applies in model space
    /// before projection. Perspective can amplify lift error and can yield parameters with no finite Cartesian image.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The lift tolerance is nonpositive or nonfinite.</exception>
    public bool TryProjectOntoPlane(PlaneProjection3d projection, double liftTolerance,
        [NotNullWhen(true)] out HomogeneousBSplineCurve? projected)
    {
        if (!(liftTolerance > 0 && double.IsFinite(liftTolerance)))
            throw new ArgumentOutOfRangeException(nameof(liftTolerance));

        projected = null;
        var valid = projection.Kind == PlaneProjection3d.ProjectionKind.Perspective
            ? HomogeneousBSplineCurve.TryGetPerspectiveNormal(projection, out _)
            : projection.TryGetParallelDirections(out _, out _, out _);
        if (!valid)
            return false;

        BSplineCurve lifted;
        try
        {
            (lifted, _) = Surface.LiftCurve(ParameterCurve, liftTolerance, surfaceDomain: SurfaceDomain);
        }
        catch (ArithmeticException)
        {
            return false;
        }

        return lifted.TryProjectOntoPlane(projection, out projected);
    }
}
