// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts chain, section_chains and loft_runs in solidcore/src/sweep/loft_sections/runs.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A loft section as consecutive authored spline pieces with optional continuation flags.</summary>
/// <param name="Pieces">The ordered clamped pieces. In a closed section, profile loops follow one another.</param>
/// <param name="ContinuesPrevious">Whether each piece comes from the same authored curve as the preceding piece.
/// A missing flag is false. The first piece in each section or loop starts a run.</param>
public sealed record LoftRunSection(ImmutableArray<BSplineCurve> Pieces, ImmutableArray<bool> ContinuesPrevious = default);

/// <summary>A prepared profile curve and the section pieces that contribute to it.</summary>
/// <param name="Curve">The fitted-basis profile on [0, 1].</param>
/// <param name="SourcePieces">The contributing authored piece indices, in section order.</param>
/// <param name="UnchangedPiece">The original piece index when its geometry and basis were retained, or null.</param>
public sealed record LoftSectionRun(BSplineCurve Curve, ImmutableArray<int> SourcePieces, int? UnchangedPiece);

public static partial class LoftSectionMatching
{
    /// <summary>Assembles matched sections into corresponding spline runs before they are skinned.</summary>
    /// <param name="sections">The sections, in loft order, already aligned at matching run boundaries.</param>
    /// <param name="closed">Whether the sections are closed and may contain separate profile loops.</param>
    /// <param name="matchTangentJoints">Whether to match endpoint speed ratios and weight rates at tangent joints across sections.</param>
    /// <param name="cancellationToken">Cancels curve assembly, splitting, and spline-basis alignment.</param>
    /// <returns>The prepared runs in section order.</returns>
    /// <remarks>Open-section corners end a run. An open section with fewer runs is split at the parameter
    /// midpoint of its longest run until its count matches. Columns containing a joined run share a spline
    /// basis. The operation matches speeds inside joined curves and retains authored tangent directions.
    /// Tangent joint matching retains the original parameterizations at joints it cannot certify.</remarks>
    /// <exception cref="ArgumentException">A section is invalid or closed sections have unequal run counts.</exception>
    /// <exception cref="ArithmeticException">A joint, split or compatible spline cannot be represented.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static ImmutableArray<ImmutableArray<LoftSectionRun>> PrepareRuns(ReadOnlySpan<LoftRunSection> sections, bool closed,
        bool matchTangentJoints = false, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (sections.IsEmpty)
            return [];
        var prepared = new List<PreparedLoftRun>[sections.Length];
        var count = 0;
        for (var i = 0; i < prepared.Length; i++)
        {
            prepared[i] = ReadLoftRuns(sections[i], closed, cancellationToken);
            count = Math.Max(count, prepared[i].Count);
        }
        foreach (var runs in prepared)
        {
            if (closed && runs.Count != count)
                throw new ArgumentException("Closed loft sections must have equal run counts.", nameof(sections));
            while (runs.Count < count)
            {
                cancellationToken.ThrowIfCancellationRequested();
                SplitLongestLoftRun(runs, cancellationToken);
            }
        }
        if (matchTangentJoints)
            MatchTangentLoftJoints(prepared, closed, cancellationToken);

        var output = Array.ConvertAll(prepared, _ => ImmutableArray.CreateBuilder<LoftSectionRun>(count));
        for (var i = 0; i < count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var column = Array.ConvertAll(prepared, runs => runs[i]);
            var joined = column.Any(run => run.RequiresCommonBasis);
            var curves = Array.ConvertAll(column, run => run.Curve);
            if (joined)
                curves = BSplineCurve.UnifyLoftCurveColumn(curves, simplifyJoinedColumn: true, cancellationToken);
            for (var section = 0; section < output.Length; section++)
            {
                var run = column[section];
                output[section].Add(new(curves[section], run.Pieces, joined ? null : run.UnchangedPiece));
            }
        }
        return [.. output.Select(runs => runs.MoveToImmutable())];
    }

    private static List<PreparedLoftRun> ReadLoftRuns(LoftRunSection section, bool closed, CancellationToken token)
    {
        ArgumentNullException.ThrowIfNull(section);
        if (section.Pieces.IsDefaultOrEmpty)
            throw new ArgumentException("Every loft section requires at least one spline piece.", nameof(section));
        var pieces = new BSplineCurve[section.Pieces.Length];
        for (var i = 0; i < pieces.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            pieces[i] = BSplineCurve.NormalizeLoftRunPiece(section.Pieces[i], nameof(section));
        }

        var runs = new List<PreparedLoftRun>();
        var first = 0;
        for (var i = 1; i < pieces.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var before = pieces[i - 1];
            var after = pieces[i];
            var meets = LoftRunEndpointsMeet(before, after);
            if (!meets && !closed)
                throw new ArgumentException("Open loft section pieces must meet in traversal order.", nameof(section));
            var authoredJoin = !section.ContinuesPrevious.IsDefault && i < section.ContinuesPrevious.Length && section.ContinuesPrevious[i];
            if (meets && authoredJoin && (closed || CarriesOn(before, after)))
                continue;
            runs.Add(JoinLoftRun(pieces, first, i, token));
            first = i;
        }
        runs.Add(JoinLoftRun(pieces, first, pieces.Length, token));
        return runs;
    }

    private static bool CarriesOn(BSplineCurve first, BSplineCurve next)
    {
        var arrives = first.EvaluateWithDerivative(1, SplineKnotSide.Left).Derivative;
        var leaves = next.EvaluateWithDerivative(0, SplineKnotSide.Right).Derivative;
        return AreLoftTangentsAligned(arrives, leaves);
    }

    private static bool AreLoftTangentsAligned(Vector3d arrives, Vector3d leaves)
    {
        const double angularTolerance = 1e-4 * (Math.PI / 180);
        return arrives.TryUnitize(out var a) && leaves.TryUnitize(out var b) &&
            a.Dot(b) > 0 && a.Cross(b).Length <= Math.Sin(angularTolerance);
    }

    private static PreparedLoftRun JoinLoftRun(BSplineCurve[] pieces, int first, int end, CancellationToken token)
    {
        if (end == first + 1)
            return new(pieces[first], [first], first);
        var segments = new BSplineJoinSegment[end - first];
        var previous = pieces[first];
        segments[0] = new(previous);
        for (var i = first + 1; i < end; i++)
        {
            token.ThrowIfCancellationRequested();
            var next = pieces[i];
            var incoming = previous.EvaluateWithDerivative(previous.DomainEnd, SplineKnotSide.Left).Derivative.Length;
            var outgoing = next.EvaluateWithDerivative(0, SplineKnotSide.Right).Derivative.Length;
            var lastSpan = previous.DomainEnd - previous.Knots[previous.ControlPoints.Length - 1];
            var firstSpan = next.Knots[next.Degree + 1];
            var width = incoming > 0 && outgoing > 0 ? outgoing / incoming : lastSpan / firstSpan;
            var boundary = previous.DomainEnd;
            var upper = boundary + width;
            if (!(boundary < upper && double.IsFinite(upper)))
                throw new ArithmeticException("A loft run cannot assign a finite width to each piece.");
            previous = next.Reparameterize(new(boundary, upper));
            segments[i - first] = new(previous);
        }
        var curve = BSplineCurve.Join(segments) ??
            throw new ArithmeticException("The loft run's pieces could not share their junctions.");
        return new(curve.Reparameterize(new(0, 1)), [.. Enumerable.Range(first, end - first)], null, RequiresCommonBasis: true);
    }

    private static void SplitLongestLoftRun(List<PreparedLoftRun> runs, CancellationToken token)
    {
        var longest = double.NegativeInfinity;
        var index = 0;
        for (var i = 0; i < runs.Count; i++)
        {
            var length = runs[i].Curve.MeasureLoftRunLength(token);
            if (length < longest)
                continue;
            longest = length;
            index = i;
        }
        var run = runs[index];
        runs[index] = run with { Curve = run.Curve.Extract(new(0, .5)).Reparameterize(new(0, 1)), UnchangedPiece = null };
        runs.Insert(index + 1, run with { Curve = run.Curve.Extract(new(.5, 1)).Reparameterize(new(0, 1)), UnchangedPiece = null });
    }

    private readonly record struct PreparedLoftRun(BSplineCurve Curve, ImmutableArray<int> Pieces, int? UnchangedPiece,
        bool RequiresCommonBasis = false);
}
