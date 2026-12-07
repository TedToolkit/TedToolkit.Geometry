// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmCrvOnSurf::EvaluateSurface, EvaluateSurfaceNormal, and EvaluateSurface1stDerivDerivs in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class CurveOnSurface
{
    /// <summary>Evaluates Cartesian surface partials at the curve's mapped position.</summary>
    /// <param name="parameter">A finite parameter in the closed curve domain.</param>
    /// <param name="maxOrderU">The highest U differentiation order, inclusive.</param>
    /// <param name="maxOrderV">The highest V differentiation order, inclusive.</param>
    /// <param name="derivatives">
    /// The destination in U-major order with V varying fastest and the position omitted.
    /// The partial of orders <c>(i, j)</c> is at <c>i * (maxOrderV + 1) + j - 1</c>.
    /// </param>
    /// <param name="side">The approach along the UV curve. An endpoint uses its in-domain span.</param>
    /// <returns>The mapped position, the raw UV coordinates and their unclamped rate along the curve.</returns>
    /// <remarks>Surface partials are evaluated at the clamped UV coordinates in the approached surface spans.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A differentiation order, parameter, or side is invalid.</exception>
    /// <exception cref="ArgumentException">The destination is too short.</exception>
    /// <exception cref="ArithmeticException">A result is nonfinite or the required workspace exceeds the supported size.</exception>
    public (Point3d Position, Point2d Uv, Vector2d UvDerivative) EvaluateSurfaceDerivatives(
        double parameter, int maxOrderU, int maxOrderV, Span<Vector3d> derivatives,
        SplineKnotSide side = SplineKnotSide.Right)
    {
        var location = EvaluateSurfaceLocation(parameter, side);
        var position = Surface.EvaluateDerivatives(location.U.Parameter, location.V.Parameter,
            maxOrderU, maxOrderV, derivatives, location.U.Side, location.V.Side);
        return (position, location.RawUv, location.RawRate);
    }

    /// <summary>Evaluates Cartesian surface partials through the specified total order at the curve.</summary>
    /// <param name="parameter">A finite parameter in the closed curve domain.</param>
    /// <param name="maxTotalOrder">The highest sum of U and V differentiation orders, inclusive.</param>
    /// <param name="derivatives">
    /// The packed destination in U-major order with V varying fastest and the position omitted.
    /// For total order two the sequence is V, VV, U, UV, UU.
    /// </param>
    /// <param name="side">The approach along the UV curve. An endpoint uses its in-domain span.</param>
    /// <returns>The mapped position, the raw UV coordinates and their unclamped rate along the curve.</returns>
    /// <remarks>Surface partials are evaluated at the clamped UV coordinates in the approached surface spans.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The order, parameter, or side is invalid.</exception>
    /// <exception cref="ArgumentException">The destination is too short.</exception>
    /// <exception cref="ArithmeticException">A result is nonfinite or the required workspace exceeds the supported size.</exception>
    public (Point3d Position, Point2d Uv, Vector2d UvDerivative) EvaluateSurfaceDerivatives(
        double parameter, int maxTotalOrder, Span<Vector3d> derivatives,
        SplineKnotSide side = SplineKnotSide.Right)
    {
        var location = EvaluateSurfaceLocation(parameter, side);
        var position = Surface.EvaluateDerivatives(location.U.Parameter, location.V.Parameter,
            maxTotalOrder, derivatives, location.U.Side, location.V.Side);
        return (position, location.RawUv, location.RawRate);
    }

    /// <summary>Evaluates the oriented unit normal of the surface at the mapped curve position.</summary>
    /// <param name="parameter">A finite parameter in the closed curve domain.</param>
    /// <param name="normal">The U-cross-V unit normal, or the zero vector if the surface has no recoverable direction.</param>
    /// <param name="side">The approach along the UV curve. An endpoint uses its in-domain span.</param>
    /// <returns>Whether a unit normal could be determined.</returns>
    /// <remarks>The normal is evaluated at the clamped UV point. At a singularity the surface evaluator attempts a limiting direction.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The parameter or side is invalid.</exception>
    /// <exception cref="ArithmeticException">The UV curve or its approach cannot be evaluated in the available range.</exception>
    public bool TryEvaluateSurfaceNormal(double parameter, out Vector3d normal, SplineKnotSide side = SplineKnotSide.Right)
    {
        var location = EvaluateSurfaceLocation(parameter, side);
        return Surface.TryEvaluateNormal(location.U.Parameter, location.V.Parameter, out normal,
            location.U.Side, location.V.Side);
    }

    /// <summary>Evaluates the first surface partials and their rates of change along the curve.</summary>
    /// <param name="parameter">A finite parameter in the closed curve domain.</param>
    /// <param name="side">The approach along the UV curve. An endpoint uses its in-domain span.</param>
    /// <returns>The unnormalized U and V tangents and their first derivatives with respect to the curve parameter.</returns>
    /// <remarks>A clamped UV coordinate contributes zero to the rate on the clamped side.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The parameter or side is invalid.</exception>
    /// <exception cref="ArithmeticException">A tangent or rate exceeds the finite range.</exception>
    public (Vector3d TangentU, Vector3d TangentV, Vector3d RateU, Vector3d RateV) EvaluateSurfaceTangentRates(
        double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        var location = EvaluateSurfaceLocation(parameter, side);
        Span<Vector3d> partials = stackalloc Vector3d[5];
        var (_, rateU, rateV) = ReadSurfaceTangentRates(location, partials);
        return (partials[2], partials[0], rateU, rateV);
    }

    private (Point3d Position, Vector3d RateU, Vector3d RateV) ReadSurfaceTangentRates(
        SurfaceLocation location, Span<Vector3d> partials)
    {
        var position = Surface.EvaluateDerivatives(location.U.Parameter, location.V.Parameter, 2, partials,
            location.U.Side, location.V.Side);
        var uRate = ScaledNumber.From(location.U.First);
        var vRate = ScaledNumber.From(location.V.First);
        var rateU = ToFinite(Term(partials[4], uRate).Add(Term(partials[3], vRate)));
        var rateV = ToFinite(Term(partials[3], uRate).Add(Term(partials[1], vRate)));
        return (position, rateU, rateV);
    }

    internal (Point2d Point, double RateU, SplineKnotSide SideU) EvaluateIntegrationUv(double parameter, SplineKnotSide side)
    {
        var limit = TryGetBreakSite(parameter, out var site)
            ? side == SplineKnotSide.Left ? site.Left : site.Right
            : default;
        var location = EvaluateSurfaceLocation(parameter, side, limit);
        return (new(location.U.Parameter, location.V.Parameter), location.U.First, location.U.Side);
    }

    private SurfaceLocation EvaluateSurfaceLocation(double parameter, SplineKnotSide side, BreakLimit limit = default)
    {
        side = InteriorSide(parameter, side);
        var (point, derivative) = ParameterCurve.EvaluateWithDerivative(parameter, side);
        var uv = SnapCrossing(parameter, new(point.X, point.Y));
        var u = MapAxis(limit.U.Knot ?? uv.X, derivative.X, 0, 0,
            SurfaceDomain.Min.X, SurfaceDomain.Max.X, side, limit.U.Approach);
        var v = MapAxis(limit.V.Knot ?? uv.Y, derivative.Y, 0, 0,
            SurfaceDomain.Min.Y, SurfaceDomain.Max.Y, side, limit.V.Approach);
        var stationaryU = !limit.U.Approach.HasValue && IsStationaryAtInteriorKnot(u, SurfaceDomain.Min.X, SurfaceDomain.Max.X, Surface.KnotsU);
        var stationaryV = !limit.V.Approach.HasValue && IsStationaryAtInteriorKnot(v, SurfaceDomain.Min.Y, SurfaceDomain.Max.Y, Surface.KnotsV);
        if (ParameterCurve.Degree > 1 && (stationaryU || stationaryV))
        {
            var (directionU, directionV) = ParameterCurve.ResolveStationaryUvApproach(parameter, side, stationaryU, stationaryV);
            u = WithApproach(u, directionU);
            v = WithApproach(v, directionV);
        }

        // A coordinate held at a rectangle edge samples the surface from within the rectangle.
        u = WithRectangleSide(u, SurfaceDomain.Min.X, SurfaceDomain.Max.X);
        v = WithRectangleSide(v, SurfaceDomain.Min.Y, SurfaceDomain.Max.Y);
        return new(new(point.X, point.Y), new(derivative.X, derivative.Y), u, v);
    }

    private static bool IsStationaryAtInteriorKnot(AxisJet location, double minimum, double maximum, ReadOnlySpan<double> knots) =>
        location.First == 0 && minimum < location.Parameter && location.Parameter < maximum &&
        knots.BinarySearch(location.Parameter) >= 0;

    private static AxisJet WithApproach(AxisJet axis, int direction) =>
        direction == 0 ? axis : axis with { Side = direction < 0 ? SplineKnotSide.Left : SplineKnotSide.Right };

    private static AxisJet WithRectangleSide(AxisJet axis, double minimum, double maximum) =>
        axis.Parameter == minimum ? axis with { Side = SplineKnotSide.Right } :
        axis.Parameter == maximum ? axis with { Side = SplineKnotSide.Left } : axis;

    private readonly record struct SurfaceLocation(Point2d RawUv, Vector2d RawRate, AxisJet U, AxisJet V);
}
