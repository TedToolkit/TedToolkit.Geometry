// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts intersect/topology_solver/projected_metric.rs from SolidCore.

namespace TedToolkit.Geometry;

public readonly partial record struct Bounds3d
{
    /// <summary>Encloses the distance after projection between any two points in the boxes.</summary>
    /// <param name="other">The second finite, bounded box.</param>
    /// <param name="normal">The finite projection normal. A unit normal gives distances in model units.</param>
    /// <param name="bounds">The outward enclosure of the projected distance on success.</param>
    /// <returns>True when both boxes and the resulting enclosure are finite and defined.</returns>
    /// <remarks>The metric is the length of (normal × displacement) × normal.
    /// A nonunit normal scales the result by its squared length.</remarks>
    public bool TryGetProjectedDistanceBounds(Bounds3d other, Vector3d normal, out ParameterInterval bounds)
    {
        bounds = default;
        return TryProjectDifference(other, normal, out var projected) && TryReadProjectedLength(projected, out bounds);
    }

    /// <summary>Bounds the projected distance and checks whether the boxes can contain a direction-aligned pair.</summary>
    /// <param name="other">The second finite, bounded box.</param>
    /// <param name="normal">The finite projection normal. Its squared length scales the distance metric.</param>
    /// <param name="direction">The finite reference direction compared with the projected displacement.</param>
    /// <param name="angleToleranceRadians">The allowed angle, from zero through π/2.</param>
    /// <param name="bounds">The outward distance enclosure over all pairs on success.</param>
    /// <param name="mayAlign">False only when every pair is proved outside both allowed directions.</param>
    /// <returns>True when the inputs are valid and the distance enclosure is finite.</returns>
    /// <remarks>The angle condition compares the projected displacement with either sense of the reference direction.
    /// A zero displacement is admissible under this condition.</remarks>
    public bool TryGetDirectedProjectedDistanceBounds(Bounds3d other, Vector3d normal, Vector3d direction,
        double angleToleranceRadians, out ParameterInterval bounds, out bool mayAlign)
    {
        bounds = default;
        mayAlign = true;
        if (!direction.IsFinite || !(angleToleranceRadians >= 0 && angleToleranceRadians <= Math.PI / 2) ||
            !TryProjectDifference(other, normal, out var projected) || !TryReadProjectedLength(projected, out bounds))
            return false;
        var axis = new RoundedVector3d(direction);
        // The upward guard on the sine can only retain more possible pairs.
        var sin = Math.Sin(angleToleranceRadians) * (1 + 1e-12);
        var limit = ((RoundedInterval)sin).Square() * projected.LengthSquared() * axis.LengthSquared();
        var offAxis = projected.Cross(axis).LengthSquared();
        if (double.IsFinite(offAxis.Low) && double.IsFinite(limit.High))
            mayAlign = offAxis.Low <= limit.High;
        return true;
    }

    private bool TryProjectDifference(Bounds3d other, Vector3d normal, out RoundedVector3d projected)
    {
        projected = default;
        if (!(IsValid && IsBounded && other.IsValid && other.IsBounded && normal.IsFinite &&
              Min.IsFinite && Max.IsFinite && other.Min.IsFinite && other.Max.IsFinite))
            return false;
        var axis = new RoundedVector3d(normal);
        projected = axis.Cross(ReadBox(other) - ReadBox(this)).Cross(axis);
        return projected.IsFinite;

        static RoundedVector3d ReadBox(Bounds3d box)
        {
            var (min, max) = (box.Min, box.Max);
            return new(new(min.X, max.X), new(min.Y, max.Y), new(min.Z, max.Z));
        }
    }

    private static bool TryReadProjectedLength(RoundedVector3d projected, out ParameterInterval bounds)
    {
        bounds = default;
        var distance = projected.Length();
        if (!(double.IsFinite(distance.Low) && double.IsFinite(distance.High) && distance.High >= distance.Low))
            return false;
        bounds = new(distance.Low, distance.High);
        return true;
    }
}
