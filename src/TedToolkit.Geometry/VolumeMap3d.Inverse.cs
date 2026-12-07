// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts analytic inversion and round-trip gap reporting in SolidCore's surface/volume/p2.rs.

namespace TedToolkit.Geometry;

/// <summary>An inverse volume candidate and its measured round-trip distance.</summary>
/// <param name="Point">The candidate in the coordinate space of the inverse query.</param>
/// <param name="Residual">The Euclidean distance from the desired output to the mapped candidate.</param>
public readonly record struct VolumeInverseSolution(Point3d Point, double Residual);

public abstract partial class VolumeMap3d
{
    /// <summary>Finds analytic inverse candidates in the first map's local coordinates and measures their residuals.</summary>
    /// <param name="point">The finite output position in model space.</param>
    /// <param name="parameterBounds">The optional hard bounds on the returned source coordinates.</param>
    /// <param name="nearestTo">An optional source-space point. If supplied, returns the closest retained candidate, with ties favoring the last.</param>
    /// <returns>The retained principal-branch candidates. A nonzero residual indicates an approximate inverse.</returns>
    /// <remarks>At a bend seam both signed parameter values are retained by default. A singular affine stage yields no candidates.</remarks>
    /// <exception cref="ArgumentException">The output position or the selection point is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The parameter bounds are invalid.</exception>
    /// <exception cref="ArithmeticException">Inversion or verification exceeds the finite range.</exception>
    public VolumeInverseSolution[] GetInverseParameters(Point3d point, Bounds3d? parameterBounds = null, Point3d? nearestTo = null)
    {
        if (!point.IsFinite)
            throw new ArgumentException("The output point must be finite.", nameof(point));
        if (nearestTo is { IsFinite: false })
            throw new ArgumentException("The selection point must be finite.", nameof(nearestTo));
        if (parameterBounds is { } bounds && (!bounds.IsValid || !bounds.IsDefined ||
            !bounds.Min.IsFinite || !bounds.Max.IsFinite))
            throw new ArgumentOutOfRangeException(nameof(parameterBounds));
        var domain = VolumeIntervalBox.Decode(parameterBounds ?? Bounds3d.Unbounded);

        var candidates = GetInverseParameterGuesses(point);
        var solutions = new List<VolumeInverseSolution>(candidates.Length);
        foreach (var candidate in candidates)
        {
            if (candidate.X < domain.X.Low || candidate.X > domain.X.High ||
                candidate.Y < domain.Y.Low || candidate.Y > domain.Y.High ||
                candidate.Z < domain.Z.Low || candidate.Z > domain.Z.High)
                continue;
            var residual = Evaluate(candidate).OffsetFrom(point).Length;
            if (!double.IsFinite(residual))
                throw new ArithmeticException("The inverse volume residual exceeds the finite range.");
            solutions.Add(new(candidate, residual));
        }
        if (nearestTo is not { } preferred || solutions.Count < 2)
            return solutions.ToArray();

        var nearest = solutions[0];
        var gap = nearest.Point.OffsetFrom(preferred).Length;
        foreach (var solution in solutions)
        {
            var distance = solution.Point.OffsetFrom(preferred).Length;
            if (distance <= gap)
            {
                nearest = solution;
                gap = distance;
            }
        }
        return [nearest];
    }

    /// <summary>Finds preimages in model space and measures their round-trip distances in model space.</summary>
    /// <param name="point">The finite output position in model space.</param>
    /// <returns>The inverse candidates in the initial input frame's model coordinates.</returns>
    /// <exception cref="ArgumentException">The output position is nonfinite.</exception>
    /// <exception cref="ArithmeticException">Inversion or verification exceeds the finite range.</exception>
    public VolumeInverseSolution[] GetInverseModelPoints(Point3d point)
    {
        var solutions = GetInverseParameters(point);
        for (var i = 0; i < solutions.Length; i++)
        {
            var input = Frame.ToWorld(solutions[i].Point);
            if (!input.IsFinite)
                throw new ArithmeticException("The inverse input point exceeds the finite range.");
            var residual = Map(input).OffsetFrom(point).Length;
            if (!double.IsFinite(residual))
                throw new ArithmeticException("The inverse volume residual exceeds the finite range.");
            solutions[i] = new(input, residual);
        }
        return solutions;
    }
}
