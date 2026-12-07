// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from the enclosure operations in SmPolarBox.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public readonly partial record struct PolarBox3d
{
    private static PolarBox3d FullSphere => new(PolarBoxKind.Unbounded, default, default, default, default);

    private bool IsPoint => Kind is PolarBoxKind.Point or PolarBoxKind.PointWithBasis;

    private double AngularSpan => IsPoint ? 0 : Math.Sqrt(AngleBounds.Size.LengthSquared);

    /// <summary>
    /// Encloses both sets of directions using a pole between their poles.
    /// Empty enclosures act as the identity. Incompatible poles yield the full sphere.
    /// </summary>
    public PolarBox3d Union(PolarBox3d other)
    {
        if (Kind == PolarBoxKind.Unbounded || other.Kind == PolarBoxKind.Unbounded)
            return FullSphere;
        if (Kind == PolarBoxKind.Empty)
            return other;
        if (other.Kind == PolarBoxKind.Empty)
            return this;

        var middle = _pole.Add(other._pole);
        if (middle.LengthSquared < SquaredZero || _pole.Dot(other._pole) < EffectiveZero)
            return FullSphere;

        var result = new PolarBox3d(middle);
        Span<Vector3d> boundary = stackalloc Vector3d[4];
        var count = CopyBoundaryDirections(boundary);
        foreach (var direction in boundary[..count])
            result = result.Include(direction);

        count = other.CopyBoundaryDirections(boundary);
        foreach (var direction in boundary[..count])
            result = result.Include(direction);

        var inputKind = Kind > other.Kind ? Kind : other.Kind;
        return result.Kind < inputKind ? result.WithKind(inputKind, result.AngleBounds) : result;
    }

    /// <summary>
    /// Encloses directions obtained by crossing the two poles and the pairs of boundary directions.
    /// Degenerate cross products are ignored. An input without a finite angular domain yields the full sphere.
    /// </summary>
    public PolarBox3d Cross(PolarBox3d other)
    {
        if (!HasAngularBounds || !other.HasAngularBounds)
            return FullSphere;

        var result = Empty;
        var poleCross = _pole.Cross(other._pole);
        if (poleCross.LengthSquared > SquaredZero)
        {
            result = new PolarBox3d(poleCross);
            if (IsPoint && other.IsPoint)
                return result;

            result = new(PolarBoxKind.Arc, result.AngleBounds, result._pole, _pole, result._pole.Cross(_pole));
        }

        Span<Vector3d> left = stackalloc Vector3d[4];
        Span<Vector3d> right = stackalloc Vector3d[4];
        var leftCount = CopyBoundaryDirections(left);
        var rightCount = other.CopyBoundaryDirections(right);
        foreach (var first in left[..leftCount])
        foreach (var second in right[..rightCount])
        {
            var cross = first.Cross(second);
            if (cross.LengthSquared > SquaredZero)
                result = result.Include(cross);
        }

        return result;
    }

    /// <summary>Checks whether this enclosure's boundary directions fit in the other angular domain.</summary>
    /// <param name="other">The enclosure in whose basis the boundary is tested.</param>
    /// <param name="tolerance">The tolerance in radians along each angular coordinate.</param>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="tolerance"/> is negative or non-finite.</exception>
    public bool IsContainedBy(PolarBox3d other, double tolerance = AngularTolerance)
    {
        if (tolerance < 0 || !double.IsFinite(tolerance))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        if (Kind == PolarBoxKind.Empty || other.Kind == PolarBoxKind.Empty)
            return false;
        if (other.Kind == PolarBoxKind.Unbounded)
            return true;
        if (other.Kind < Kind && !(IsPoint && other.IsPoint))
            return false;

        Span<Vector3d> boundary = stackalloc Vector3d[4];
        var count = CopyBoundaryDirections(boundary);
        foreach (var direction in boundary[..count])
        {
            if (!other.AngleBounds.Contains(other.Project(direction), tolerance))
                return false;
        }

        return true;
    }

    /// <summary>Checks mutual containment of the angular domains at the default angular tolerance.</summary>
    public bool HasSameDirections(PolarBox3d other) => IsContainedBy(other) && other.IsContainedBy(this);

    /// <summary>
    /// Checks for separation of the two double-sided angular enclosures.
    /// Returns false when the boundary projections cannot establish separation.
    /// </summary>
    public bool IsDisjointFrom(PolarBox3d other)
    {
        if (!HasAngularBounds || !other.HasAngularBounds)
            return false;

        var alignment = Math.Abs(_pole.Dot(other._pole));
        if (IsPoint && other.IsPoint)
            return alignment <= 1 - ArcTolerance;

        var poleAngle = Math.Acos(Math.Min(1, alignment));
        if (poleAngle > AngularSpan + other.AngularSpan + ArcTolerance)
            return true;
        if (poleAngle < Math.PI / 16)
            return false;

        var sign = EvaluateNormalized(0.5, 0.5).Dot(other.EvaluateNormalized(0.5, 0.5)) < 0 ? -1 : 1;
        var firstProjection = IsPoint ? null : ClassifyProjectedBoundary(other, sign);
        return firstProjection ?? (!other.IsPoint && other.ClassifyProjectedBoundary(this, sign) == true);
    }

    /// <summary>Checks separation from the two-sided cone about a direction and its opposite.</summary>
    /// <param name="axis">The cone axis.</param>
    /// <param name="halfAngle">The cone half angle in radians.</param>
    /// <exception cref="ArgumentException"><paramref name="axis"/> has non-finite squared length.</exception>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="halfAngle"/> is negative or non-finite.</exception>
    public bool IsDisjointFromCone(Vector3d axis, double halfAngle)
    {
        ValidateCone(axis, halfAngle);
        return HasAngularBounds && IsDisjointFromConeCore(axis, halfAngle);
    }

    /// <summary>
    /// Projects the pole into the plane perpendicular to the supplied axis, then tests for separation
    /// from the two-sided cone along that projection. A vanishing projection cannot establish separation.
    /// </summary>
    /// <exception cref="ArgumentException"><paramref name="axis"/> has non-finite squared length.</exception>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="halfAngle"/> is negative or non-finite.</exception>
    public bool IsPerpendicularDisjointFromCone(Vector3d axis, double halfAngle)
    {
        ValidateCone(axis, halfAngle);
        if (!HasAngularBounds)
            return false;

        var perpendicular = axis.Cross(_pole).Cross(axis);
        var squaredLength = perpendicular.LengthSquared;
        return squaredLength >= SquaredZero && double.IsFinite(squaredLength)
            && IsDisjointFromConeCore(perpendicular, halfAngle);
    }

    /// <summary>
    /// Tests for a perpendicular direction using the boundary vectors. Empty and unbounded enclosures
    /// allow a perpendicular direction.
    /// </summary>
    /// <exception cref="ArgumentException"><paramref name="direction"/> has non-finite squared length.</exception>
    public bool HasDirectionPerpendicularTo(Vector3d direction)
    {
        if (!double.IsFinite(direction.LengthSquared))
            throw new ArgumentException("The direction must have a finite squared length.", nameof(direction));
        if (!HasAngularBounds)
            return true;

        const double perpendicularTolerance = 100 * ArcTolerance;
        direction.TryUnitize(out var unit);
        Span<Vector3d> boundary = stackalloc Vector3d[4];
        var count = CopyBoundaryDirections(boundary);
        var sign = 0;
        foreach (var sample in boundary[..count])
        {
            if (Math.Abs(sample.Dot(unit)) < perpendicularTolerance)
                return true;

            var dot = sample.Dot(direction);
            var nextSign = dot > perpendicularTolerance ? 1 : dot < -perpendicularTolerance ? -1 : 0;
            if (nextSign == 0)
                continue;
            if (sign == -nextSign)
                return true;
            sign = nextSign;
        }

        return false;
    }

    /// <summary>
    /// Compares the lengths of the angular diagonals using the native state rules and tolerance.
    /// </summary>
    public bool HasLargerSpanThan(PolarBox3d other)
    {
        if (Kind == PolarBoxKind.Empty || other.Kind == PolarBoxKind.Empty)
            return false;
        if (Kind == PolarBoxKind.Unbounded)
            return other.Kind != PolarBoxKind.Unbounded;
        if (other.IsPoint)
            return !IsPoint;

        return AngularSpan > other.AngularSpan + EffectiveZero;
    }

    private static void ValidateCone(Vector3d axis, double halfAngle)
    {
        if (!double.IsFinite(axis.LengthSquared))
            throw new ArgumentException("The cone axis must have a finite squared length.", nameof(axis));
        if (halfAngle < 0 || !double.IsFinite(halfAngle))
            throw new ArgumentOutOfRangeException(nameof(halfAngle));
    }

    private bool IsDisjointFromConeCore(Vector3d axis, double halfAngle)
    {
        var alignedAxis = _pole.Dot(axis) < 0 ? axis.Scale(-1) : axis;
        if (IsPoint)
            return alignedAxis.LengthSquared > SquaredZero && alignedAxis.AngleTo(_pole) > halfAngle;

        return !AngleBounds.Expand(halfAngle).Contains(Project(alignedAxis));
    }

    private bool? ClassifyProjectedBoundary(PolarBox3d other, int sign)
    {
        Span<Vector3d> boundary = stackalloc Vector3d[4];
        var count = other.CopyBoundaryDirections(boundary);
        var projected = new Bounds2d(Project(boundary[0].Scale(sign)));
        foreach (var direction in boundary[1..count])
        {
            var angles = Project(direction.Scale(sign));
            if (AngleBounds.Contains(angles))
                return false;
            projected = projected.Include(angles);
        }

        return projected.Expand(ArcTolerance).IsDisjointFrom(AngleBounds) ? true : null;
    }
}
