// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the local foot and Greville seed in nurbs-grid-mesh/src/surface.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Returns the Greville parameters of the Cartesian control point with the least squared distance to a target.</summary>
    /// <param name="target">The finite model-space target.</param>
    /// <returns>One starting parameter pair for a local surface projection.</returns>
    /// <remarks>Ties use the first point in control grid order.</remarks>
    /// <exception cref="ArgumentException">The target is nonfinite.</exception>
    public Point2d GetNearestControlPointSeed(Point3d target)
    {
        if (!target.IsFinite)
            throw new ArgumentException("The target must be finite.", nameof(target));
        var nearest = 0;
        var distance = double.PositiveInfinity;
        for (var i = 0; i < _controlPoints.Length; i++)
        {
            var next = _controlPoints[i].OffsetFrom(target).LengthSquared;
            if (next < distance)
            {
                distance = next;
                nearest = i;
            }
        }
        return new(Greville(_knotsU.AsSpan(nearest / _countV + 1, DegreeU)),
            Greville(_knotsV.AsSpan(nearest % _countV + 1, DegreeV)));

        // The fixed Rust seed sums its knot window in order before dividing by the degree.
        static double Greville(ReadOnlySpan<double> knots)
        {
            var sum = -0d;
            foreach (var knot in knots)
                sum += knot;
            return sum / knots.Length;
        }
    }

    /// <summary>Searches for a local foot on the active surface starting from the supplied parameters.</summary>
    /// <param name="target">The finite spatial point.</param>
    /// <param name="seed">Finite starting parameters. Outside seeds use continuation for the first step.</param>
    /// <returns>The parameters and evaluated point reached, with the distance to the target.</returns>
    /// <remarks>The local Gauss–Newton step solves along a domain side if only one parameter would exit.
    /// The result depends on the seed and supplies an upper bound on the global closest-point distance.</remarks>
    /// <exception cref="ArgumentException">The target or seed is nonfinite.</exception>
    /// <exception cref="ArithmeticException">An evaluation or the final distance exceeds the finite range.</exception>
    public SurfaceProjection FindFootNear(Point3d target, Point2d seed)
    {
        if (!target.IsFinite)
            throw new ArgumentException("The target must be finite.", nameof(target));
        if (!double.IsFinite(seed.X) || !double.IsFinite(seed.Y))
            throw new ArgumentException("The seed must be finite.", nameof(seed));

        var (u0, u1) = DomainU;
        var (v0, v1) = DomainV;
        var (u, v) = seed;
        var toleranceU = (u1 - u0) * 1e-12;
        var toleranceV = (v1 - v0) * 1e-12;
        for (var step = 0; step < 30; step++)
        {
            var (point, du, dv) = EvaluateForTrim(new(u, v));
            var residual = target.OffsetFrom(point);
            var a = du.LengthSquared;
            var b = du.Dot(dv);
            var c = dv.LengthSquared;
            var determinant = a * c - b * b;
            if (determinant == 0 || !double.IsFinite(determinant))
                break;

            var e = du.Dot(residual);
            var f = dv.Dot(residual);
            var nextU = u + (c * e - b * f) / determinant;
            var nextV = v + (a * f - b * e) / determinant;
            var outsideU = nextU < u0 || nextU > u1;
            var outsideV = nextV < v0 || nextV > v1;
            if (outsideU && !outsideV && c > 0)
                nextV = v + f / c;
            else if (outsideV && !outsideU && a > 0)
                nextU = u + e / a;
            if (double.IsNaN(nextU) || double.IsNaN(nextV))
                break;
            nextU = Math.Clamp(nextU, u0, u1);
            nextV = Math.Clamp(nextV, v0, v1);
            var settled = Math.Abs(nextU - u) < toleranceU && Math.Abs(nextV - v) < toleranceV;
            (u, v) = (nextU, nextV);
            if (settled)
                break;
        }

        var parameters = new Point2d(Math.Clamp(u, u0, u1), Math.Clamp(v, v0, v1));
        var foot = Evaluate(parameters.X, parameters.Y);
        var distance = target.OffsetFrom(foot).Length;
        return double.IsFinite(distance) ? new(parameters, foot, distance)
            : throw new ArithmeticException("The local projection distance exceeds the finite range.");
    }

    /// <summary>Searches from one seed and accepts the resulting foot when it meets a distance criterion.</summary>
    /// <param name="target">The finite spatial point.</param>
    /// <param name="seed">The starting surface parameters.</param>
    /// <param name="maximumDistance">The nonnegative maximum model-space distance.</param>
    /// <param name="projection">The local foot on success, or the default value.</param>
    /// <returns>True when the local search meets the distance criterion.</returns>
    /// <exception cref="ArgumentException">The target or seed is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance criterion is negative or NaN.</exception>
    /// <exception cref="ArithmeticException">An evaluation or the final distance exceeds the finite range.</exception>
    public bool TryProjectNear(Point3d target, Point2d seed, double maximumDistance, out SurfaceProjection projection)
    {
        if (!(maximumDistance >= 0))
            throw new ArgumentOutOfRangeException(nameof(maximumDistance));
        projection = FindFootNear(target, seed);
        if (projection.Distance <= maximumDistance)
            return true;
        projection = default;
        return false;
    }
}
