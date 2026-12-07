// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the translation and rotation coordinate systems in sweep/topology_sweep/geometry.rs.

namespace TedToolkit.Geometry;

/// <summary>The local frames at both ends of a geometric sweep and its spatial motion.</summary>
/// <param name="Start">The starting frame at the supplied point.</param>
/// <param name="End">The starting frame carried by the sweep.</param>
/// <param name="Transform">The world-space rigid motion from start to end.</param>
public readonly record struct SweepMotion(Frame3d Start, Frame3d End, Transform3d Transform);

public static partial class SweepPathQueries
{
    private const double SweepEffectiveZero = 1e-12;

    /// <summary>Finds the local frames and motion for a straight sweep.</summary>
    /// <param name="point">The finite starting point.</param>
    /// <param name="displacement">The finite displacement. The sweep frame's Z axis follows this vector.</param>
    /// <param name="motion">The start and end frames and translation on success.</param>
    /// <returns>True when the displacement defines a frame and the terminal point is finite.</returns>
    /// <remarks>The starting X direction is the projection of the least-aligned world axis. Ties prefer X, then Y.</remarks>
    public static bool TryGetTranslationMotion(Point3d point, Vector3d displacement, out SweepMotion motion)
    {
        motion = default;
        var (x, y, z) = (Math.Abs(displacement.X), Math.Abs(displacement.Y), Math.Abs(displacement.Z));
        Vector3d least = x <= y && x <= z ? new(1, 0, 0) : y <= z ? new(0, 1, 0) : new(0, 0, 1);
        if (!displacement.Cross(least).TryUnitize(out var frameY) ||
            !frameY.Cross(displacement).TryUnitize(out var frameX) ||
            !Frame3d.TryCreate(point, frameX, frameY, out var start) ||
            !Frame3d.TryCreate(point.Along(displacement, 1), frameX, frameY, out var end))
            return false;
        motion = new(start, end, Transform3d.CreateTranslation(displacement));
        return true;
    }

    /// <summary>Finds the local frames and motion for a rotation sweep.</summary>
    /// <param name="point">The finite starting point. The frame's Y axis points away from the rotation axis.</param>
    /// <param name="axis">The axis line. The frame's X axis follows the signed direction of rotation.</param>
    /// <param name="angleRadians">The signed angle in radians with magnitude at most one turn.</param>
    /// <param name="motion">The start and end frames and rigid rotation on success.</param>
    /// <returns>True when the point is sufficiently far from the axis and both frames are finite.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The axis or angle is invalid.</exception>
    public static bool TryGetRotationMotion(Point3d point, Line3d axis, double angleRadians, out SweepMotion motion)
    {
        var direction = ReadRotationAxis(axis, angleRadians);
        motion = default;
        var offset = point.OffsetFrom(axis.Origin);
        var onAxis = axis.Origin.Along(direction, offset.Dot(direction));
        var radial = point.OffsetFrom(onAxis);
        if (!radial.TryGetLengthAndDirection(out var length, out var radialDirection) ||
            !(length >= SweepEffectiveZero * (1 + point.MaximumMagnitude)) ||
            !Frame3d.TryCreate(point, direction, radialDirection, out var start))
            return false;
        var transform = GetRotationTransform(axis.Origin, direction, Math.Abs(angleRadians));
        if (!Frame3d.TryCreate(transform.Transform(point), transform.Transform(start.XAxis), transform.Transform(start.YAxis), out var end))
            return false;
        motion = new(start, end, transform);
        return true;
    }

    /// <summary>Returns the rigid motion of a single geometric rotation sweep.</summary>
    /// <param name="axis">A finite point and nonzero direction defining the axis.</param>
    /// <param name="angleRadians">The signed angle in radians with magnitude at most one turn.</param>
    /// <returns>The world-space rotation. A full turn, within 1e-12 degrees, returns the identity.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The axis or angle is invalid.</exception>
    /// <exception cref="ArithmeticException">The motion exceeds the finite coordinate range.</exception>
    public static Transform3d GetRotationSweepTransform(Line3d axis, double angleRadians)
    {
        var transform = GetRotationTransform(axis.Origin, ReadRotationAxis(axis, angleRadians), Math.Abs(angleRadians));
        if (!transform.Origin.IsFinite)
            throw new ArithmeticException("The rotation sweep transform exceeds the finite coordinate range.");
        return transform;
    }

    /// <summary>Determines whether repeated rotation steps complete a single turn.</summary>
    /// <param name="angleRadians">The signed angle of each step, with magnitude at most one turn.</param>
    /// <param name="repetitions">The nonnegative count of steps.</param>
    /// <returns>True when the accumulated magnitude falls within 1e-12 degrees of one turn.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The step angle or count is invalid, or the total exceeds one turn.</exception>
    public static bool IsRotationSweepClosed(double angleRadians, int repetitions)
    {
        if (!(Math.Abs(angleRadians) <= Math.Tau))
            throw new ArgumentOutOfRangeException(nameof(angleRadians));
        if (repetitions < 0)
            throw new ArgumentOutOfRangeException(nameof(repetitions));
        return IsRotationSweepClosedDegrees(double.RadiansToDegrees(Math.Abs(angleRadians)), repetitions);
    }

    internal static bool IsRotationSweepClosedDegrees(double stepDegrees, int repetitions)
    {
        var total = repetitions * stepDegrees;
        if (total > 360 + SweepEffectiveZero)
            throw new ArgumentOutOfRangeException(nameof(repetitions), "The repeated rotation exceeds one turn.");
        return total > 360 - SweepEffectiveZero && total < 360 + SweepEffectiveZero;
    }

    internal static Vector3d ReadRotationAxis(Line3d axis, double angleRadians)
    {
        if (!axis.Origin.IsFinite || !axis.Direction.TryNormalizeDirection(out var direction))
            throw new ArgumentOutOfRangeException(nameof(axis));
        if (!(Math.Abs(angleRadians) <= Math.Tau))
            throw new ArgumentOutOfRangeException(nameof(angleRadians));
        return angleRadians < 0 ? direction.Scale(-1) : direction;
    }

    private static Transform3d GetRotationTransform(Point3d center, Vector3d direction, double magnitudeRadians) =>
        double.RadiansToDegrees(magnitudeRadians) < 360 - SweepEffectiveZero
            ? Transform3d.Identity.Rotate(center, direction, magnitudeRadians) : Transform3d.Identity;
}
