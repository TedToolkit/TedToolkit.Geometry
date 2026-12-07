// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts ruled_srf in nurbs/srf_common.rs and create_skin in sweep/api_surfaces.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Builds a ruled surface between two spline boundary curves.</summary>
    /// <param name="first">The boundary at zero along the ruling direction.</param>
    /// <param name="last">The boundary at one along the ruling direction.</param>
    /// <param name="rulingDirection">The surface parameter along each straight ruling.</param>
    /// <returns>A tensor-product spline of degree one along the rulings.</returns>
    /// <remarks>The boundary curves are made compatible before construction. Different parameter domains are
    /// mapped to [0, 1], and close interior knots can be aligned. Rational boundaries are interpolated in
    /// homogeneous coordinates, so position along each ruling need not vary at constant speed.</remarks>
    /// <exception cref="ArgumentNullException">A boundary curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The ruling direction is invalid.</exception>
    /// <exception cref="ArithmeticException">The compatible representation exceeds the available precision.</exception>
    public static BSplineSurface CreateRuled(BSplineCurve first, BSplineCurve last,
        SurfaceParameterAxis rulingDirection = SurfaceParameterAxis.V)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(last);
        if (rulingDirection is not (SurfaceParameterAxis.U or SurfaceParameterAxis.V))
            throw new ArgumentOutOfRangeException(nameof(rulingDirection));
        var compatible = BSplineCurve.MakeCompatible([first, last], knotTolerance: null);
        var surface = CreateRuledBand(compatible[0], compatible[1]);
        return rulingDirection == SurfaceParameterAxis.U ? surface : surface.SwapUV();
    }

    /// <summary>Interpolates a spline skin through section curves at chord-length sites.</summary>
    /// <param name="sections">At least two oriented curves in skin order.</param>
    /// <returns>A surface whose U parameter advances across sections, with degree at most three in U.</returns>
    /// <remarks>The section curves are made compatible before computing the interpolation sites.</remarks>
    /// <exception cref="ArgumentException">The section curves are invalid.</exception>
    /// <exception cref="ArithmeticException">The compatible form or its interpolation cannot be represented.</exception>
    public static BSplineSurface CreateSkin(ReadOnlySpan<BSplineCurve> sections) =>
        CreateLoft(BSplineCurve.MakeCompatible(sections, knotTolerance: null), new(AssumeCompatibleSections: true)).Surface;

    internal static BSplineSurface CreateRuledBand(BSplineCurve first, BSplineCurve last)
    {
        var count = first.ControlPoints.Length;
        var points = new Point3d[checked(count * 2)];
        first.ControlPoints.CopyTo(points);
        last.ControlPoints.CopyTo(points.AsSpan(count));
        var weights = first.Weights.IsEmpty && last.Weights.IsEmpty ? [] : new double[points.Length];
        if (weights.Length > 0)
        {
            Array.Fill(weights, 1);
            first.Weights.CopyTo(weights);
            last.Weights.CopyTo(weights.AsSpan(count));
        }
        return CreateUnclamped(1, first.Degree, points, [0, 0, 1, 1], first.Knots, weights);
    }
}
