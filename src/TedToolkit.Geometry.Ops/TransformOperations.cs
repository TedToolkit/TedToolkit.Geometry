// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts fit_between, point_may_reach_box, and turn_between in SolidCore's solidcore-ops/src/affine.rs.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Affine operations and spatial checks on portable geometric coordinates.</summary>
public static class TransformOperations
{
    /// <summary>Gets the axis and angle of the least turn between portable directions.</summary>
    /// <param name="from">The starting direction.</param>
    /// <param name="to">The target direction.</param>
    /// <param name="axis">The unit axis on success.</param>
    /// <param name="angleRadians">The turn from zero to π radians on success, subject to floating-point range.</param>
    /// <returns>True when both directions have finite components and a nonzero computed length.</returns>
    public static bool TryGetTurnBetween(Coordinate3 from, Coordinate3 to, out Coordinate3 axis, out double angleRadians)
    {
        var direction = new Vector3d(from.X, from.Y, from.Z);
        var success = direction.TryGetLeastTurnTo(new(to.X, to.Y, to.Z), out var turnAxis, out angleRadians);
        axis = new(turnAxis.X, turnAxis.Y, turnAxis.Z);
        return success;
    }

    /// <summary>Checks whether a portable point may lie within the requested distance of a box.</summary>
    /// <param name="min">The box's minimum corner.</param>
    /// <param name="max">The box's maximum corner.</param>
    /// <param name="point">The point in the same coordinate system as the box.</param>
    /// <param name="reach">The distance in model units.</param>
    /// <returns>Whether the point remains a candidate after the conservative per-axis test.</returns>
    public static bool PointMayReachBox(Coordinate3 min, Coordinate3 max, Coordinate3 point, double reach) =>
        new Bounds3d(min.X, min.Y, min.Z, max.X, max.Y, max.Z).MayReachPoint(new(point.X, point.Y, point.Z), reach);

    /// <summary>Fits a proper rigid or affine transform to ordered portable point pairs.</summary>
    /// <inheritdoc cref="Transform3d.TryFitPointSets" path="/param|/returns|/remarks"/>
    public static bool TryFitPointSets(ReadOnlySpan<Coordinate3> source, ReadOnlySpan<Coordinate3> target,
        out PointSetTransformFit fit)
    {
        fit = default;
        if (source.IsEmpty || source.Length != target.Length)
            return false;
        Span<Point3d> from = source.Length <= 64 ? stackalloc Point3d[source.Length] : new Point3d[source.Length];
        Span<Point3d> to = target.Length <= 64 ? stackalloc Point3d[target.Length] : new Point3d[target.Length];
        for (var i = 0; i < source.Length; i++)
        {
            from[i] = new(source[i].X, source[i].Y, source[i].Z);
            to[i] = new(target[i].X, target[i].Y, target[i].Z);
        }
        return Transform3d.TryFitPointSets(from, to, out fit);
    }
}
