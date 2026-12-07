// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from the planar line routines in SmGeomUtility.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>An infinite planar line parameterized as an origin plus a scaled direction.</summary>
/// <param name="Origin">The point at parameter zero.</param>
/// <param name="Direction">The displacement per unit of parameter.</param>
public readonly record struct Line2d(Point2d Origin, Vector2d Direction) : ICurve2d
{
    private const double EffectiveZero = 1e-12;
    private const double SquaredZero = 1e-24;

    /// <summary>Evaluates the line at a natural parameter.</summary>
    public Point2d Evaluate(double parameter) => Origin.Along(Direction, parameter);

    double ICurve2d.DomainStart => double.NegativeInfinity;
    double ICurve2d.DomainEnd => double.PositiveInfinity;
    Point2d ICurve2d.Evaluate(double parameter, SplineKnotSide side) => Evaluate(parameter);
    (Point2d Point, Vector2d Derivative) ICurve2d.EvaluateWithDerivative(double parameter, SplineKnotSide side) =>
        (Evaluate(parameter), Direction);

    /// <summary>Returns the point projection and its distance. A negligible direction uses parameter zero.</summary>
    public (double Parameter, Point2d Point, double Distance) ClosestPointTo(Point2d point)
    {
        var offsetX = point.X - Origin.X;
        var offsetY = point.Y - Origin.Y;
        var squared = Direction.LengthSquared;
        var parameter = squared < SquaredZero
            ? 0 : (offsetX * Direction.X + offsetY * Direction.Y) / squared;

        var closest = Evaluate(parameter);
        var gapX = point.X - closest.X;
        var gapY = point.Y - closest.Y;
        return (parameter, closest, Math.Sqrt(gapX * gapX + gapY * gapY));
    }

    /// <summary>Finds the natural parameters of the intersection of two lines.</summary>
    /// <returns>False for degenerate or nearly parallel lines, or when the parameters are non-finite.</returns>
    public bool TryIntersect(Line2d other, out (double FirstParameter, double SecondParameter) parameters)
    {
        parameters = default;
        if (!(Direction.LengthSquared >= SquaredZero) ||
            !(other.Direction.LengthSquared >= SquaredZero))
            return false;

        var size = Math.Max(
            Math.Max(MaximumComponent(Origin.X, Origin.Y), MaximumComponent(Direction.X, Direction.Y)),
            Math.Max(MaximumComponent(other.Origin.X, other.Origin.Y), MaximumComponent(other.Direction.X, other.Direction.Y)));
        var tolerance = EffectiveZero * (1 + size);
        var determinant = -Direction.X * other.Direction.Y + Direction.Y * other.Direction.X;
        if (Math.Abs(determinant) < tolerance)
            return false;

        var x = Origin.X - other.Origin.X;
        var y = Origin.Y - other.Origin.Y;
        var first = (other.Direction.Y * x - other.Direction.X * y) / determinant;
        var second = (Direction.Y * x - Direction.X * y) / determinant;
        if (!double.IsFinite(first) || !double.IsFinite(second))
            return false;
        parameters = (first, second);
        return true;
    }

    private static double MaximumComponent(double x, double y) => Math.Max(Math.Abs(x), Math.Abs(y));
}
