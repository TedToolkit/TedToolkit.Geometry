// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts surface degeneracy and flat corner classification in SmSurface.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private const double DefaultDegeneracyTolerance = SurfaceNeighborhoodTolerance / 10;
    private const double DefaultTangentAngleTolerance = Math.PI / 1_800_000;

    private static readonly (double U, double V)[] PointDegeneracySamples =
        [(0, 0), (1, 1), (0, 1), (1, 0), (.5, .333), (.5, .666), (.333, .5), (.666, .5), (.5, .5)];

    private static readonly (double U, double V)[] CurveDiagonalSamples =
        [(.333, .333), (.666, .666), (.333, .666), (.666, .333)];

    /// <summary>Samples the surface over a rectangle for point or curve degeneracy.</summary>
    /// <param name="domain">The rectangle to test, or null for the active rectangle.</param>
    /// <param name="distanceTolerance">A finite, nonnegative model tolerance for point size and small tangents.</param>
    /// <param name="angleToleranceRadians">A finite tangent angle tolerance from zero to π/2 radians.</param>
    /// <returns>The sampled classification. A point takes precedence when both tests apply.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The rectangle or a tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A sampled position exceeds the available coordinate range.</exception>
    public SurfaceDegeneracy ClassifyDegeneracy(
        Bounds2d? domain = null, double distanceTolerance = DefaultDegeneracyTolerance,
        double angleToleranceRadians = DefaultTangentAngleTolerance)
    {
        ValidatePoleTolerance(distanceTolerance, nameof(distanceTolerance));
        ValidateFlatCornerAngle(angleToleranceRadians);
        var bounds = ValidateActiveDomain(domain, nameof(domain));
        if (IsDegeneratePointCore(bounds, distanceTolerance))
            return SurfaceDegeneracy.Point;
        if (bounds.U.Length == 0 || bounds.V.Length == 0)
            return SurfaceDegeneracy.Curve;
        return IsDegenerateCurveCore(bounds, distanceTolerance, angleToleranceRadians)
            ? SurfaceDegeneracy.Curve
            : SurfaceDegeneracy.None;
    }

    /// <summary>Checks whether the positions and tangents sampled over a rectangle fit a point.</summary>
    /// <param name="domain">The rectangle to test, or null for the active rectangle.</param>
    /// <param name="distanceTolerance">A finite, nonnegative distance in model units.</param>
    /// <exception cref="ArgumentOutOfRangeException">The rectangle or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A sampled position exceeds the available coordinate range.</exception>
    public bool IsDegeneratePoint(Bounds2d? domain = null, double distanceTolerance = DefaultDegeneracyTolerance)
    {
        ValidatePoleTolerance(distanceTolerance, nameof(distanceTolerance));
        return IsDegeneratePointCore(ValidateActiveDomain(domain, nameof(domain)), distanceTolerance);
    }

    /// <summary>Checks whether the given rectangle reduces to a curve.</summary>
    /// <param name="domain">The rectangle to test, or null for the active rectangle.</param>
    /// <param name="distanceTolerance">A finite, nonnegative distance in model units.</param>
    /// <param name="angleToleranceRadians">A finite tangent angle tolerance from zero to π/2 radians.</param>
    /// <exception cref="ArgumentOutOfRangeException">The rectangle or a tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A sampled position exceeds the available coordinate range.</exception>
    public bool IsDegenerateCurve(
        Bounds2d? domain = null, double distanceTolerance = DefaultDegeneracyTolerance,
        double angleToleranceRadians = DefaultTangentAngleTolerance) =>
        ClassifyDegeneracy(domain, distanceTolerance, angleToleranceRadians) == SurfaceDegeneracy.Curve;

    /// <summary>Checks for parallel or antiparallel nondegenerate partials at an active-domain parameter.</summary>
    /// <param name="u">A finite parameter in the U domain.</param>
    /// <param name="v">A finite parameter in the V domain.</param>
    /// <param name="angleToleranceRadians">A finite angle tolerance from zero to π/2 radians.</param>
    /// <exception cref="ArgumentOutOfRangeException">A parameter or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The position exceeds the available coordinate range.</exception>
    public bool IsFlatCorner(double u, double v, double angleToleranceRadians = DefaultTangentAngleTolerance)
    {
        ValidateFlatCornerAngle(angleToleranceRadians);
        ValidateDerivativeLocation(u, v, SplineKnotSide.Right, SplineKnotSide.Right);
        return IsFlatCornerCore(u, v, angleToleranceRadians, out _);
    }

    /// <summary>Checks whether any of the four active corners has parallel or antiparallel nondegenerate partials.</summary>
    /// <param name="angleToleranceRadians">A finite angle tolerance from zero to π/2 radians.</param>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A corner position exceeds the available coordinate range.</exception>
    public bool HasFlatCorners(double angleToleranceRadians = DefaultTangentAngleTolerance)
    {
        ValidateFlatCornerAngle(angleToleranceRadians);
        return CollectFlatCorners(angleToleranceRadians, null) != SurfaceCorners.None;
    }

    /// <summary>Reports the mask and locations of flat corners of the active rectangle.</summary>
    /// <param name="angleToleranceRadians">A finite angle tolerance from zero to π/2 radians.</param>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A corner position exceeds the available coordinate range.</exception>
    public (SurfaceCorners Corners, SurfaceFlatCorner3d[] Locations) GetFlatCorners(
        double angleToleranceRadians = DefaultTangentAngleTolerance)
    {
        ValidateFlatCornerAngle(angleToleranceRadians);
        var locations = new List<SurfaceFlatCorner3d>(4);
        var corners = CollectFlatCorners(angleToleranceRadians, locations);
        return (corners, locations.ToArray());
    }

    private bool IsDegeneratePointCore(Bounds2d bounds, double distanceTolerance)
    {
        if (bounds.Min == bounds.Max)
            return true;

        var widthU = ScaledNumber.From(bounds.U.Length);
        var widthV = ScaledNumber.From(bounds.V.Length);
        var start = ReadDegeneracyTangents(bounds, 0, 0, out var du0, out var dv0);
        var end = ReadDegeneracyTangents(bounds, 1, 1, out var du1, out var dv1);
        var scale = ScaledNumber.From(1).Add(ScaledNumber.From(start.MaximumMagnitude)).Add(ScaledNumber.From(end.MaximumMagnitude));
        var limit = GreaterTolerance(distanceTolerance, scale.Multiply(ScaledNumber.From(1e-9)));
        if (!Fits(start, du0, dv0) || !Fits(end, du1, dv1))
            return false;

        foreach (var (u, v) in PointDegeneracySamples.AsSpan(2))
        {
            var point = ReadDegeneracyTangents(bounds, u, v, out var du, out var dv);
            if (!Fits(point, du, dv))
                return false;
        }
        return true;

        bool Fits(Point3d point, ScaledVector3d du, ScaledVector3d dv) =>
            IsShorter(PositionOffset(point, start).Length, limit) &&
            IsShorter(du.Length.Multiply(widthU), limit) && IsShorter(dv.Length.Multiply(widthV), limit);
    }

    private bool IsDegenerateCurveCore(Bounds2d bounds, double distanceTolerance, double angleTolerance)
    {
        var minU = ReadClosurePosition(bounds.Min);
        var minUmaxV = ReadClosurePosition(new(bounds.Min.X, bounds.Max.Y));
        var scale = ScaledNumber.From(1 + Math.Max(minU.MaximumMagnitude, minUmaxV.MaximumMagnitude));
        var tolerance = GreaterTolerance(distanceTolerance, scale.Multiply(ScaledNumber.From(SurfaceEffectiveZero)));
        var widthU = ScaledNumber.From(bounds.U.Length);
        var widthV = ScaledNumber.From(bounds.V.Length);
        var zero = ScaledNumber.From(SurfaceEffectiveZero);

        var allParallel = true;
        var smallU = true;
        var smallV = true;
        foreach (var (u, v) in PointDegeneracySamples)
            if (!Check(u, v))
                return false;
        foreach (var (u, v) in CurveDiagonalSamples)
            if (!Check(u, v))
                return false;
        return true;

        bool Check(double u, double v)
        {
            ReadDegeneracyTangents(bounds, u, v, out var du, out var dv);
            var lengthU = du.Length;
            var lengthV = dv.Length;
            var extentU = lengthU.Multiply(widthU);
            var extentV = lengthV.Multiply(widthV);
            smallU &= IsShorter(extentU, tolerance);
            smallV &= IsShorter(extentV, tolerance);
            allParallel = allParallel && !extentU.MagnitudeWithin(zero) && !extentV.MagnitudeWithin(zero) &&
                TangentsAreParallel(du, dv, lengthU, lengthV, angleTolerance);
            return smallU || smallV || allParallel;
        }
    }

    private Point3d ReadDegeneracyTangents(
        Bounds2d bounds, double fractionU, double fractionV, out ScaledVector3d du, out ScaledVector3d dv)
    {
        var u = bounds.U.Evaluate(fractionU);
        var v = bounds.V.Evaluate(fractionV);
        var point = ReadScaledSurfaceTangents(u, v,
            fractionU == 1 && bounds.U.Length > 0 ? SplineKnotSide.Left : SplineKnotSide.Right,
            fractionV == 1 && bounds.V.Length > 0 ? SplineKnotSide.Left : SplineKnotSide.Right, out var firstU, out var firstV);
        du = firstU.Coordinates;
        dv = firstV.Coordinates;
        return point;
    }

    private bool IsFlatCornerCore(double u, double v, double angleTolerance, out Point3d point)
    {
        point = ReadScaledSurfaceTangents(u, v, SplineKnotSide.Right, SplineKnotSide.Right, out var du, out var dv);
        var a = du.Coordinates;
        var b = dv.Coordinates;
        var lengthU = a.Length;
        var lengthV = b.Length;
        var minimum = ScaledNumber.From(2 * SurfaceNeighborhoodTolerance);
        return !IsShorter(lengthU, minimum) && !IsShorter(lengthV, minimum) &&
            TangentsAreParallel(a, b, lengthU, lengthV, angleTolerance);
    }

    private SurfaceCorners CollectFlatCorners(double angleTolerance, List<SurfaceFlatCorner3d>? locations)
    {
        var corners = SurfaceCorners.None;
        for (var i = 0; i < 4; i++)
        {
            var u = (i & 2) == 0 ? DomainU.Start : DomainU.End;
            var v = (i & 1) == 0 ? DomainV.Start : DomainV.End;
            if (!IsFlatCornerCore(u, v, angleTolerance, out var point))
                continue;
            var corner = (SurfaceCorners)(1 << i);
            corners |= corner;
            locations?.Add(new(corner, new(u, v), point));
        }
        return corners;
    }

    private static bool TangentsAreParallel(
        ScaledVector3d du, ScaledVector3d dv, ScaledNumber lengthU, ScaledNumber lengthV, double angleTolerance)
    {
        var unitU = du.Unit(lengthU);
        var unitV = dv.Unit(lengthV);
        return Math.Atan2(unitU.Cross(unitV).Length, Math.Abs(unitU.Dot(unitV))) < angleTolerance;
    }

    private static ScaledNumber GreaterTolerance(double supplied, ScaledNumber floor)
    {
        var value = ScaledNumber.From(supplied);
        return IsShorter(value, floor) ? floor : value;
    }

    private static void ValidateFlatCornerAngle(double angleToleranceRadians)
    {
        if (!(0 <= angleToleranceRadians && angleToleranceRadians <= Math.PI / 2))
            throw new ArgumentOutOfRangeException(nameof(angleToleranceRadians));
    }
}
