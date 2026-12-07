// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts test_roll_over, join_intervals_on_face, squeeze_rail, and the recovery dispatch in blend/fillet_solver/p5.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>The recovery required after checking a pair of blend rails.</summary>
public enum BlendRolloverKind
{
    /// <summary>Both rails stay on their supports.</summary>
    Retained,
    /// <summary>One or both rails contain multiple intervals for staged recovery.</summary>
    Segmented,
    /// <summary>A whole rail leaves its face at a closed blend that meets itself.</summary>
    Full,
    /// <summary>A whole rail leaves its face without a self-meeting closed corner.</summary>
    RequiresClosedCorner,
}

/// <summary>Represents a candidate blend rail and the original face on which it was traced.</summary>
/// <param name="Face">The original support face in the B-rep.</param>
/// <param name="Curve">The spatial rail, or an authored curve on the face with its original UV chart.</param>
/// <param name="Interval">The modeled interval, or null for the curve's finite natural interval.</param>
public sealed record BlendRolloverRail(BrepFaceId Face, ICurve3d Curve, ParameterInterval? Interval = null);

/// <summary>Represents the retained classification intervals of a candidate rail.</summary>
/// <param name="Intervals">The classified intervals in ascending parameter order after joining and end removal.</param>
/// <param name="SmallInteriorIntervals">Short interior intervals that require re-solving their crossings before they can be removed.</param>
public sealed record BlendRolloverRailAnalysis(ImmutableArray<BrepFaceCurveInterval> Intervals,
    ImmutableArray<ParameterInterval> SmallInteriorIntervals)
{
    /// <summary>Gets whether every retained interval of the rail is outside the original face.</summary>
    public bool IsOutside => !Intervals.IsDefaultOrEmpty &&
        Intervals.All(part => part.Midpoint.Classification.Location == BrepFacePointLocation.Outside);
}

/// <summary>Represents the choice of recovery and the classified inputs to it.</summary>
/// <param name="Kind">The recovery selected for the pair.</param>
/// <param name="First">The first rail's classification.</param>
/// <param name="Second">The second rail's classification.</param>
public sealed record BlendRolloverAnalysis(BlendRolloverKind Kind, BlendRolloverRailAnalysis First, BlendRolloverRailAnalysis Second);

public sealed partial class Brep
{
    /// <summary>Classifies both blend rails and selects the applicable rollover recovery.</summary>
    /// <param name="first">The first rail and its original support.</param>
    /// <param name="second">The second rail and its original support.</param>
    /// <param name="meetsAtClosedCorner">Whether the blend meets itself at a closed join or turn.</param>
    /// <param name="analysis">The recovery decision and the retained classifications on success.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for rail classification.</param>
    /// <param name="cancellationToken">Cancels projection and classification.</param>
    /// <returns>True when both rails can be classified and retain an interval.</returns>
    /// <remarks>
    /// Adjoining intervals on the face or its boundary are joined. Short intervals at either end
    /// are removed when their spatial endpoint distance is at most fifty times the tolerance.
    /// Short interior intervals are returned for a crossing refinement.
    /// </remarks>
    /// <exception cref="ArgumentNullException">A rail or curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A face ID, curve interval, or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryAnalyzeBlendRollover(BlendRolloverRail first, BlendRolloverRail second, bool meetsAtClosedCorner,
        [NotNullWhen(true)] out BlendRolloverAnalysis? analysis, double tolerance = 1e-6, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ArgumentNullException.ThrowIfNull(first.Curve);
        ArgumentNullException.ThrowIfNull(second.Curve);
        if (!(tolerance > 0 && double.IsFinite(50 * tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();
        analysis = null;
        if (!TryAnalyzeRail(first, tolerance, cancellationToken, out var a) ||
            !TryAnalyzeRail(second, tolerance, cancellationToken, out var b))
            return false;

        var kind = BlendRolloverKind.Segmented;
        if (a.Intervals.Length == 1 && b.Intervals.Length == 1)
        {
            if (!(a.IsOutside || b.IsOutside))
                kind = BlendRolloverKind.Retained;
            else
                kind = meetsAtClosedCorner ? BlendRolloverKind.Full : BlendRolloverKind.RequiresClosedCorner;
        }
        analysis = new(kind, a, b);
        return true;
    }

    private bool TryAnalyzeRail(BlendRolloverRail rail, double tolerance, CancellationToken cancellationToken,
        [NotNullWhen(true)] out BlendRolloverRailAnalysis? analysis)
    {
        analysis = null;
        var interval = rail.Interval ?? new ParameterInterval(rail.Curve.DomainStart, rail.Curve.DomainEnd);
        if (!TryClassifyFaceCurve(rail.Face, rail.Curve, interval, out var classification, tolerance,
                testMembership: false, cancellationToken, splitAtChartBounds: false))
            return false;
        var parts = new List<BrepFaceCurveInterval>(classification.Intervals.Length);
        foreach (var part in classification.Intervals)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (parts.Count == 0 || part.Midpoint.Classification.Location == BrepFacePointLocation.Outside ||
                parts[^1].Midpoint.Classification.Location == BrepFacePointLocation.Outside)
            {
                parts.Add(part);
                continue;
            }
            var previous = parts[^1];
            var mid = previous.Midpoint.Classification.Location == BrepFacePointLocation.Interior ? previous.Midpoint : part.Midpoint;
            parts[^1] = new(previous.Start, mid, part.End);
        }

        var small = ImmutableArray.CreateBuilder<ParameterInterval>();
        var count = parts.Count;
        if (count > 1)
        {
            var threshold = 50 * tolerance;
            for (var i = count - 1; i >= 0; i--)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var part = parts[i];
                var start = rail.Curve.Evaluate(part.Start.Parameter, part.Start.Side);
                var end = rail.Curve.Evaluate(part.End.Parameter, part.End.Side);
                if (start.OffsetFrom(end).Length > threshold)
                    continue;
                if (i == 0 || i == count - 1)
                    parts.RemoveAt(i);
                else
                    small.Add(part.Parameters);
            }
        }
        if (parts.Count == 0)
            return false;
        small.Reverse();
        analysis = new([.. parts], small.ToImmutable());
        return true;
    }
}
