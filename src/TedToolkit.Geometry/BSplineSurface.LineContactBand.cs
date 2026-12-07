// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts strip enclosure in solidcore/src/surface/surface/certified_line.rs. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A parameter box retained by a conservative search near a line.</summary>
/// <param name="SurfaceParameters">The rectangle in the spline's parameter chart.</param>
/// <param name="FootParameters">The finite enclosure of projected parameters when available, in the input line's units.</param>
/// <param name="IsInside">True when every point of the box meets the distance and foot range limits.</param>
public readonly record struct SplineLineBandBox(Bounds2d SurfaceParameters, ParameterInterval? FootParameters, bool IsInside);

/// <summary>The retained boxes and work count of a conservative line band search.</summary>
/// <param name="CandidateBoxes">Boxes covering all qualifying spline points in the search rectangle.</param>
/// <param name="ExaminedBoxes">The number of boxes processed before termination.</param>
/// <param name="BudgetReached">Whether some boxes remain unexamined because the budget ran out.</param>
public sealed record SplineLineBandEnclosure(ImmutableArray<SplineLineBandBox> CandidateBoxes, int ExaminedBoxes, bool BudgetReached)
{
    /// <summary>Whether the search proved that no spline point satisfies both limits.</summary>
    public bool IsExcluded => CandidateBoxes.IsEmpty;
}

public sealed partial class BSplineSurface
{
    /// <summary>Encloses the part of a spline chart within a distance of a line and a range of projected parameters.</summary>
    /// <param name="line">The line with a finite origin and a finite nonzero direction.</param>
    /// <param name="surfaceRange">The finite positive UV rectangle inside the active spline domain.</param>
    /// <param name="lineRange">The finite positive-width range of perpendicular feet in the line's original parameter.</param>
    /// <param name="distanceTolerance">The finite positive perpendicular distance in model units.</param>
    /// <param name="boxBudget">The maximum number of boxes to examine.</param>
    /// <param name="cancellationToken">Cancels the search between boxes.</param>
    /// <returns>A conservative cover that retains possible tangencies and near misses near the line.</returns>
    /// <remarks>A retained box without proof of inclusion may contain no qualifying point.</remarks>
    /// <exception cref="ArgumentException">The origin or direction of the line is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A range, tolerance, or budget is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public SplineLineBandEnclosure EncloseLineContactBand(Line3d line, Bounds2d surfaceRange, ParameterInterval lineRange,
        double distanceTolerance, int boxBudget = 4096, CancellationToken cancellationToken = default)
    {
        ValidateLineSearchArguments(line, surfaceRange, lineRange, boxBudget);
        if (!(distanceTolerance > 0 && double.IsFinite(distanceTolerance)))
            throw new ArgumentOutOfRangeException(nameof(distanceTolerance));

        line.Direction.TryNormalizeDirection(out var unit);
        var direction = new RoundedVector3d(unit);
        var origin = new RoundedVector3d(line.Origin);
        var pending = new Stack<(Bounds2d Range, int Depth)>();
        var retained = ImmutableArray.CreateBuilder<SplineLineBandBox>();
        var examined = 0;
        pending.Push((surfaceRange, 0));
        while (examined < boxBudget && pending.TryPop(out var item))
        {
            cancellationToken.ThrowIfCancellationRequested();
            examined++;
            var (range, depth) = item;
            var u = range.U;
            var v = range.V;
            SurfaceCertification.GapSurfaceJet jet = default;
            var hasJet = IsLineProofRange(_knotsU, DegreeU, u.Min, u.Max, allowSmoothKnots: false) &&
                IsLineProofRange(_knotsV, DegreeV, v.Min, v.Max, allowSmoothKnots: false) &&
                SurfaceCertification.TryReadGapSurfaceJet(this, new(u.Min, u.Max), new(v.Min, v.Max), 1, out jet, useDifferenceNets: true);
            ParameterInterval? feet = null;
            if (hasJet && TryEncloseLineDistances(jet.Position - origin, line.Direction, out var distances, out var stations))
            {
                if (distances.Min > distanceTolerance || stations.Max < lineRange.Min || stations.Min > lineRange.Max)
                    continue;
                if (distances.Max <= distanceTolerance && lineRange.Contains(stations.Min) && lineRange.Contains(stations.Max))
                {
                    retained.Add(new(range, stations, IsInside: true));
                    continue;
                }
                feet = stations;
            }

            if (depth >= MaximumLineSearchDepth || !TrySplitLineSearchBox(range, surfaceRange, direction, jet, out var lower,
                    out var upper, hasJet ? distanceTolerance / 2 : 0))
                retained.Add(new(range, feet, IsInside: false));
            else
            {
                pending.Push((upper, depth + 1));
                pending.Push((lower, depth + 1));
            }
        }

        foreach (var item in pending)
            retained.Add(new(item.Range, null, IsInside: false));
        return new(retained.ToImmutable(), examined, pending.Count > 0);
    }
}
