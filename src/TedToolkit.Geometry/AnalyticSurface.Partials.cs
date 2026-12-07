// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the analytic partials in SolidCore's eval/plan/partials.rs. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class PlanarSurface3d
{
    /// <summary>Evaluates the affine point and Cartesian partials through the requested total order.</summary>
    /// <param name="u">The finite U parameter.</param>
    /// <param name="v">The finite V parameter.</param>
    /// <param name="maxTotalOrder">The highest sum of U and V differentiation orders, from zero through four.</param>
    /// <param name="derivatives">The packed partials in U-major order, with V varying fastest and position omitted.
    /// At order two the sequence is V, VV, U, UV, UU. Extra entries are untouched.</param>
    /// <returns>The evaluated Cartesian point.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A parameter or the order is invalid.</exception>
    /// <exception cref="ArgumentException">The destination is too short.</exception>
    /// <exception cref="ArithmeticException">The evaluated point exceeds the finite range.</exception>
    public Point3d EvaluateDerivatives(double u, double v, int maxTotalOrder, Span<Vector3d> derivatives)
    {
        var count = AnalyticSurfacePartials.ValidateDestination(maxTotalOrder, derivatives.Length);
        var point = Evaluate(u, v);
        derivatives[..count].Clear();
        if (maxTotalOrder != 0)
        {
            derivatives[0] = AxisV;
            derivatives[maxTotalOrder] = AxisU;
        }
        return point;
    }
}

public sealed partial class PlacedRevolutionSurface3d
{
    /// <summary>Evaluates the placed point and exact mixed partials of the revolution.</summary>
    /// <param name="u">The finite U parameter in the authored axis order.</param>
    /// <param name="v">The finite V parameter in the authored axis order.</param>
    /// <param name="maxTotalOrder">The highest sum of U and V differentiation orders, from zero through four.</param>
    /// <param name="derivatives">The packed U-major partials, with V varying fastest and the position omitted.
    /// Extra entries are untouched.</param>
    /// <param name="profileSide">The one-sided limit at an interior profile knot. Endpoints use the in-domain limit.</param>
    /// <returns>The evaluated Cartesian point.</returns>
    /// <remarks>The two axes follow the authored order. Angular partials are per radian, and closed profile parameters wrap.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A parameter, side, or order is invalid.</exception>
    /// <exception cref="ArgumentException">The destination is too short.</exception>
    /// <exception cref="ArithmeticException">The point or a partial exceeds the finite range.</exception>
    /// <exception cref="NotSupportedException">The source profile cannot provide a required derivative.</exception>
    public Point3d EvaluateDerivatives(double u, double v, int maxTotalOrder, Span<Vector3d> derivatives,
        SplineKnotSide profileSide = SplineKnotSide.Right)
    {
        AnalyticSurfacePartials.ValidateDestination(maxTotalOrder, derivatives.Length);
        if (profileSide is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(profileSide));
        var (parameter, angle) = ReadParameters(u, v);
        Span<Vector3d> profile = stackalloc Vector3d[5];
        var point = ReadMeridianPartials(parameter, profile[1..(maxTotalOrder + 1)], profileSide);
        profile[0] = point.OffsetFrom(AxisOrigin);

        var trig = Math.SinCos(angle);
        Span<Vector3d> rotated = stackalloc Vector3d[5];
        for (var i = 0; i <= maxTotalOrder; i++)
            rotated[i] = Rotate(profile[i], trig);
        var placed = Placement.Transform(AxisOrigin.Along(rotated[0], 1));
        if (!placed.IsFinite)
            throw new ArithmeticException("The evaluated point exceeds the finite range.");

        var index = 0;
        for (var i = 0; i <= maxTotalOrder; i++)
        {
            for (var j = i == 0 ? 1 : 0; j <= maxTotalOrder - i; j++)
            {
                var profileOrder = ProfileParameterFirst ? i : j;
                var angularOrder = ProfileParameterFirst ? j : i;
                var partial = rotated[profileOrder];
                for (var k = 0; k < angularOrder; k++)
                    partial = _unitAxis.Cross(partial);
                partial = Placement.Transform(partial);
                if (!partial.IsFinite)
                    throw new ArithmeticException("An evaluated partial exceeds the finite range.");
                derivatives[index++] = partial;
            }
        }
        return placed;
    }

    private Point3d ReadMeridianPartials(double parameter, Span<Vector3d> derivatives, SplineKnotSide side)
    {
        if (derivatives.IsEmpty)
            return Profile.Evaluate(parameter, side);
        switch (Profile)
        {
            case BSplineCurve spline:
                return spline.EvaluateDerivatives(parameter, derivatives, side);
            case HomogeneousBSplineCurve homogeneous:
                return homogeneous.EvaluateDerivatives(parameter, derivatives, side);
            case HermiteCurve3d hermite:
                return hermite.EvaluateDerivatives(parameter, derivatives, side);
            case Line3d or LineSegment3d or Polyline3d:
                var linear = Profile.EvaluateJet(parameter, side);
                derivatives.Clear();
                derivatives[0] = linear.FirstDerivative;
                return linear.Position;
        }

        var profile = Profile.EvaluateJet(parameter, side);
        derivatives[0] = profile.FirstDerivative;
        if (derivatives.Length >= 2)
            derivatives[1] = profile.SecondDerivative;
        if (derivatives.Length >= 3)
            derivatives[2] = profile.ThirdDerivative ?? throw new NotSupportedException("The profile has no third derivative.");
        if (derivatives.Length >= 4)
            derivatives[3] = Profile switch
            {
                Circle3d or CircularArc3d or Ellipse3d => profile.SecondDerivative.Scale(-1),
                EllipticalArc3d arc => profile.SecondDerivative.Scale(-arc.SweepRadians * arc.SweepRadians),
                _ => throw new NotSupportedException("The profile has no fourth derivative."),
            };
        return profile.Position;
    }
}

internal static class AnalyticSurfacePartials
{
    internal static int ValidateDestination(int maxTotalOrder, int length)
    {
        if (maxTotalOrder is < 0 or > CertifiedSplinePartials.Order)
            throw new ArgumentOutOfRangeException(nameof(maxTotalOrder));
        var count = (maxTotalOrder + 1) * (maxTotalOrder + 2) / 2 - 1;
        if (length < count)
            throw new ArgumentException("The destination does not hold all requested partials.", "derivatives");
        return count;
    }
}
