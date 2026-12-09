// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts ends_meet and loop_runs in solidcore/src/curve/path.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public static partial class SweepPathQueries
{
    /// <summary>Returns consecutive runs ending within tolerance of each run’s first point.</summary>
    /// <param name="path">The bounded curves in traversal order.</param>
    /// <param name="tolerance">The inclusive finite nonnegative distance in model units.</param>
    /// <returns>Half-open ranges in input order. Returns the whole input as one range if a tail stays open or the input is empty.</returns>
    /// <remarks>The comparison uses measured terminal distances. Use <see cref="CompareClosedLoop"/> to certify every join in a run.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or nonfinite.</exception>
    /// <exception cref="ArgumentNullException">A curve is null.</exception>
    /// <exception cref="ArgumentException">A curve has a nonfinite domain endpoint.</exception>
    /// <exception cref="ArithmeticException">An endpoint cannot be represented as a finite point.</exception>
    public static ImmutableArray<Range> GetClosedLoopRuns(ReadOnlySpan<ICurve3d> path, double tolerance = 1e-6)
    {
        CertifiedGeometry.ValidateTolerance(tolerance);
        var ranges = ImmutableArray.CreateBuilder<Range>();
        var first = default(Point3d);
        var from = 0;
        for (var i = 0; i < path.Length; i++)
        {
            var start = ReadLoopRunEndpoint(path[i], atEnd: false);
            var end = ReadLoopRunEndpoint(path[i], atEnd: true);
            if (i == from)
                first = start;
            if (end.OffsetFrom(first).Length > tolerance)
                continue;

            ranges.Add(from..(i + 1));
            from = i + 1;
        }
        return ranges.Count > 0 && from == path.Length ? ranges.ToImmutable() : [0..path.Length];
    }

    /// <summary>Checks the measured distance between the first curve’s start and the last curve’s end.</summary>
    /// <param name="path">The bounded curves in traversal order.</param>
    /// <param name="tolerance">The inclusive finite nonnegative distance in model units.</param>
    /// <returns>True when the path is nonempty and its terminal distance is at most the tolerance.</returns>
    /// <remarks>Use <see cref="CompareClosedLoop"/> to certify all adjacent joins as well as the terminal pair.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or nonfinite.</exception>
    /// <exception cref="ArgumentNullException">The first or last curve is null.</exception>
    /// <exception cref="ArgumentException">A measured endpoint has a nonfinite parameter.</exception>
    /// <exception cref="ArithmeticException">A measured endpoint cannot be represented as a finite point.</exception>
    public static bool EndsMeet(ReadOnlySpan<ICurve3d> path, double tolerance = 1e-6)
    {
        CertifiedGeometry.ValidateTolerance(tolerance);
        return !path.IsEmpty && ReadLoopRunEndpoint(path[^1], atEnd: true)
            .OffsetFrom(ReadLoopRunEndpoint(path[0], atEnd: false)).Length <= tolerance;
    }

    private static Point3d ReadLoopRunEndpoint(ICurve3d curve, bool atEnd)
    {
        ArgumentNullException.ThrowIfNull(curve);
        var parameter = atEnd ? curve.DomainEnd : curve.DomainStart;
        if (!double.IsFinite(parameter))
            throw new ArgumentException("A loop run needs a finite curve endpoint parameter.", nameof(curve));
        var point = curve.Evaluate(parameter, atEnd ? SplineKnotSide.Left : SplineKnotSide.Right);
        return point.IsFinite ? point : throw new ArithmeticException("A loop run endpoint exceeds the finite range.");
    }
}
