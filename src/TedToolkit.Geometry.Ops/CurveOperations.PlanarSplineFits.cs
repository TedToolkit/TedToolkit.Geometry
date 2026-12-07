// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/fit_projection.rs and the projected fit in conic_projection.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>The portable pieces of a projected fit and their optional complete linear extent.</summary>
/// <param name="Pieces">The exact planar spline pieces in target coordinates.</param>
/// <param name="LinearExtent">The full line or point extent when the fitted projection certifies one.</param>
public sealed record ProjectedPlanarFit(ImmutableArray<ProjectedPlanarSpline> Pieces, PlanarLinearExtent? LinearExtent);

public static partial class CurveOperations
{
    /// <summary>Interpolates planar sample records as exact polynomial cubic pieces within a control budget.</summary>
    /// <param name="points">The ordered interpolation points in source plane coordinates.</param>
    /// <param name="maximumControls">The maximum number of controls in any piece, from four through 16384.</param>
    /// <param name="mode">The natural or periodic end conditions.</param>
    /// <returns>The spline records in traversal order.</returns>
    /// <inheritdoc cref="PlanarSplineFits.FitControlSplines" path="/exception"/>
    public static UvCurveRecord[] FitPlanarSplines(ReadOnlySpan<Coordinate2> points, int maximumControls,
        PlanarFitMode mode = PlanarFitMode.Natural) =>
        Array.ConvertAll(PlanarSplineFits.FitControlSplines(ReadPlanarFitSamples(points), maximumControls, mode), UvCurveConverter.ToRecord);

    /// <summary>Projects the exact interpolation of portable planar samples.</summary>
    /// <param name="points">The ordered interpolation samples in source plane coordinates.</param>
    /// <param name="source">The orthonormal source plane frame.</param>
    /// <param name="target">The orthonormal target plane frame.</param>
    /// <param name="maximumControls">The maximum controls per projected piece, from four through 16384.</param>
    /// <param name="mode">The natural or periodic end conditions.</param>
    /// <param name="findLinearExtent">Whether to classify collapsed projections.</param>
    /// <returns>The target-plane spline records and optional complete linear extent.</returns>
    /// <inheritdoc cref="PlanarSplineOperations.ProjectFit" path="/exception"/>
    public static ProjectedPlanarFit ProjectFitSpline(ReadOnlySpan<Coordinate2> points, Frame3d source, Frame3d target,
        int maximumControls, PlanarFitMode mode = PlanarFitMode.Natural, bool findLinearExtent = true)
    {
        var fit = PlanarSplineOperations.ProjectFit(ReadPlanarFitSamples(points), source, target, maximumControls, mode, findLinearExtent);
        var records = ImmutableArray.CreateBuilder<ProjectedPlanarSpline>(fit.Pieces.Length);
        foreach (var piece in fit.Pieces)
            records.Add(new(UvCurveConverter.ToRecord(piece.Spline), piece.LinearExtent));
        return new(records.MoveToImmutable(), fit.LinearExtent);
    }

    private static Point2d[] ReadPlanarFitSamples(ReadOnlySpan<Coordinate2> points)
    {
        var samples = new Point2d[points.Length];
        for (var i = 0; i < samples.Length; i++)
            samples[i] = new(points[i].X, points[i].Y);
        return samples;
    }
}
