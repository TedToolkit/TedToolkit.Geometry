// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts exact fitted-spline projection and coalesce_linear in SolidCore.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A projected fit curve with its exact pieces and optional complete linear image.</summary>
/// <param name="Pieces">The projected spline pieces in the source traversal order.</param>
/// <param name="LinearExtent">The full extent when every piece lies on one line or point within roundoff.</param>
public sealed record PlanarFitProjection(ImmutableArray<PlanarSplineProjection> Pieces, PlanarLinearExtent? LinearExtent);

public static partial class PlanarSplineOperations
{
    /// <summary>Fits a planar interpolation in its source coordinates and projects its exact spline pieces.</summary>
    /// <param name="points">The ordered interpolation samples in source plane coordinates.</param>
    /// <param name="source">The orthonormal source plane frame.</param>
    /// <param name="target">The orthonormal target plane frame.</param>
    /// <param name="maximumControls">The maximum controls per projected piece, from four through 16384.</param>
    /// <param name="mode">The natural or periodic end conditions in the source plane.</param>
    /// <param name="findLinearExtent">Whether to classify and measure a collapsed image.</param>
    /// <returns>The exact projected splines and any complete linear extent.</returns>
    /// <exception cref="ArgumentException">The frames or samples are invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The mode or control budget is invalid.</exception>
    /// <exception cref="ArithmeticException">The interpolation or projection cannot be represented with finite coordinates.</exception>
    public static PlanarFitProjection ProjectFit(ReadOnlySpan<Point2d> points, Frame3d source, Frame3d target,
        int maximumControls, PlanarFitMode mode = PlanarFitMode.Natural, bool findLinearExtent = true)
    {
        ValidateFrame(source, nameof(source));
        ValidateFrame(target, nameof(target));
        var curves = PlanarSplineFits.FitControlSplines(points, maximumControls, mode);
        var pieces = ImmutableArray.CreateBuilder<PlanarSplineProjection>(curves.Length);
        foreach (var curve in curves)
            pieces.Add(Project(ReadPlanar(curve), target, source, findLinearExtent));
        var result = pieces.MoveToImmutable();
        return new(result, findLinearExtent ? MergeLinearExtents(result) : null);
    }

    private static PlanarLinearExtent? MergeLinearExtents(ImmutableArray<PlanarSplineProjection> pieces)
    {
        if (pieces[0].LinearExtent is not { } first)
            return null;
        if (pieces.Length == 1)
            return first;
        var ends = new Point2d[2 * pieces.Length];
        for (var i = 0; i < pieces.Length; i++)
        {
            if (pieces[i].LinearExtent is not { } extent)
                return null;
            ends[2 * i] = extent.Start;
            ends[2 * i + 1] = extent.End;
        }

        var start = first.Start;
        var length = 0d;
        var direction = default(Vector2d);
        var scale = 1d;
        foreach (var point in ends)
        {
            var offset = point.OffsetFrom(start);
            var distance = double.Hypot(offset.X, offset.Y);
            if (!double.IsFinite(distance))
                return null;
            if (distance >= length)
            {
                length = distance;
                direction = offset;
            }
            scale = Math.Max(scale, Math.Max(Math.Abs(point.X), Math.Abs(point.Y)));
        }
        var tolerance = scale * (128 * Roundoff);
        if (length <= tolerance)
            return new(start, start);

        var axis = new Vector2d(direction.X / length, direction.Y / length);
        var low = 0d;
        var high = 0d;
        foreach (var point in ends)
        {
            var offset = point.OffsetFrom(start);
            if (Math.Abs(axis.Cross(offset)) > tolerance)
                return null;
            var parameter = offset.Dot(axis);
            low = Math.Min(low, parameter);
            high = Math.Max(high, parameter);
        }
        var a = start.Along(axis, low);
        var b = start.Along(axis, high);
        return double.IsFinite(a.X) && double.IsFinite(a.Y) && double.IsFinite(b.X) && double.IsFinite(b.Y) ? new(a, b) : null;
    }
}
