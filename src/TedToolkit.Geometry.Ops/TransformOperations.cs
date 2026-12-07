// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts fit_between in SolidCore's solidcore-ops/src/affine.rs.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Transformation operations on portable geometric coordinates.</summary>
public static class TransformOperations
{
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
