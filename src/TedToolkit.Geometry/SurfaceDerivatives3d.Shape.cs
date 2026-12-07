// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts smsurf_CheckShapeMatch in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public readonly partial record struct SurfaceDerivatives3d
{
    /// <summary>Compares positions, unoriented normals, and curvatures along this evaluation's U and V tangents.</summary>
    /// <param name="other">The surface evaluation to compare.</param>
    /// <param name="distanceTolerance">The finite, nonnegative position tolerance in model units.</param>
    /// <param name="angleTolerance">The finite, nonnegative normal angle tolerance in radians.</param>
    /// <param name="curvatureTolerance">The finite, nonnegative absolute difference allowed in normal curvature.</param>
    /// <param name="matches">Whether all comparisons pass. A failed evaluation sets it to false.</param>
    /// <returns>Whether the comparison could determine a match or a difference.</returns>
    /// <remarks>
    /// Distance and curvature differences may equal their tolerances. The normal angle must be strictly
    /// below its tolerance. Opposite normals are accepted and their
    /// curvatures are compared with reversed signs. The curvature test samples only the two parameter directions.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">A tolerance is negative or nonfinite.</exception>
    public bool TryMatchLocalShape(
        SurfaceDerivatives3d other, double distanceTolerance, double angleTolerance, double curvatureTolerance, out bool matches)
    {
        ValidateTolerance(distanceTolerance, nameof(distanceTolerance));
        ValidateTolerance(angleTolerance, nameof(angleTolerance));
        ValidateTolerance(curvatureTolerance, nameof(curvatureTolerance));
        matches = false;

        if (!Position.IsFinite || !other.Position.IsFinite)
            return false;
        var delta = new ScaledVector3d(
            ScaledNumber.From(Position.X).Subtract(ScaledNumber.From(other.Position.X)),
            ScaledNumber.From(Position.Y).Subtract(ScaledNumber.From(other.Position.Y)),
            ScaledNumber.From(Position.Z).Subtract(ScaledNumber.From(other.Position.Z)));
        if (!delta.Length.MagnitudeWithin(ScaledNumber.From(distanceTolerance)))
            return true;

        if (!TryGetCurvatureEvaluation(null, out var first) || !other.TryGetCurvatureEvaluation(null, out var second))
            return false;
        var alignment = first.Normal.Dot(second.Normal);
        var angle = Math.Atan2(first.Normal.Cross(second.Normal).Length, Math.Abs(alignment));
        if (!(angle < angleTolerance))
            return true;

        var sign = ScaledNumber.From(alignment < 0 ? -1 : 1);
        var tolerance = ScaledNumber.From(curvatureTolerance);
        if (!TryMatchSection(DerivativeV, first, second, sign, tolerance, out var vMatches))
            return false;
        if (!vMatches)
            return true;
        return TryMatchSection(DerivativeU, first, second, sign, tolerance, out matches);
    }

    private static bool TryMatchSection(
        Vector3d tangent, SurfaceCurvatureEvaluation first, SurfaceCurvatureEvaluation second,
        ScaledNumber sign, ScaledNumber tolerance, out bool matches)
    {
        matches = false;
        var direction = ScaledVector3d.From(tangent);
        if (!first.TryMeasureNormalCurvature(direction, out var firstCurvature) ||
            !second.TryMeasureNormalCurvature(direction, out var secondCurvature))
            return false;
        matches = firstCurvature.Multiply(sign).Subtract(secondCurvature).MagnitudeWithin(tolerance);
        return true;
    }

    private static void ValidateTolerance(double tolerance, string name)
    {
        if (!(double.IsFinite(tolerance) && tolerance >= 0))
            throw new ArgumentOutOfRangeException(name);
    }
}
