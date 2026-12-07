// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts collection-wide assembly and witness ownership from ssi/src/intersect.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A fitted intersection piece with the chart index for each parameter curve.</summary>
/// <param name="Trace">The spatial spline and its two aligned parameter curves.</param>
/// <param name="FirstPatch">The zero-based index on the first side.</param>
/// <param name="SecondPatch">The zero-based index on the second side.</param>
public readonly record struct SplinePatchIntersectionPiece(FittedSplineIntersectionTrace Trace, int FirstPatch, int SecondPatch);

/// <summary>A connected intersection curve that can cross chart boundaries.</summary>
public sealed class SplinePatchIntersectionCurve
{
    internal SplinePatchIntersectionCurve(SplinePatchIntersectionPiece[] pieces, bool isClosed) =>
        (Pieces, IsClosed) = (pieces, isClosed);

    /// <summary>The pieces in traversal order, each with its original pair of charts.</summary>
    public ReadOnlyMemory<SplinePatchIntersectionPiece> Pieces { get; }

    /// <summary>Whether the final piece connects back to the first in model space.</summary>
    public bool IsClosed { get; }
}

/// <summary>The curves, isolated contacts, and junctions of two spline patch collections.</summary>
public sealed class SplinePatchSetIntersection
{
    internal SplinePatchSetIntersection(SplinePatchIntersectionCurve[] curves, SurfaceIntersectionTracePoint[] points,
        SurfaceIntersectionTracePoint[] junctions) =>
        (Curves, Points, Junctions) = (curves, points, junctions);

    /// <summary>The connected curves, separated where they cannot be joined within tolerance.</summary>
    public ReadOnlyMemory<SplinePatchIntersectionCurve> Curves { get; }

    /// <summary>The isolated contacts with one witness per distinct model-space point.</summary>
    public ReadOnlyMemory<SurfaceIntersectionTracePoint> Points { get; }

    /// <summary>The junctions with one witness per distinct model-space point.</summary>
    public ReadOnlyMemory<SurfaceIntersectionTracePoint> Junctions { get; }
}

public static partial class SurfaceIntersections
{
    /// <summary>Traces the intersection of two collections of bounded spline charts.</summary>
    /// <param name="first">The first side's oriented patches.</param>
    /// <param name="second">The second side's oriented patches.</param>
    /// <param name="tolerance">The positive finite model distance for feature resolution and fit deviation.</param>
    /// <param name="intersection">The connected curves and contacts on success. An empty collection gives an empty result.</param>
    /// <param name="cancellationToken">Cancels pair traversal and cross-patch assembly.</param>
    /// <returns>True if every candidate pair resolves.</returns>
    /// <remarks>
    /// Pieces keep the source charts' knot domains and their own spline parameters. Traversal follows the
    /// pair orientations and joins nearby ends in model space. At a junction it can reverse an incident
    /// piece to connect the most nearly opposite branches. The input arrangement is untrimmed beyond each
    /// patch's own working rectangle.
    /// </remarks>
    /// <exception cref="ArgumentNullException">A collection or one of its patches is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryIntersectSplinePatchSets(IReadOnlyList<PreparedSplineIntersectionPatch> first,
        IReadOnlyList<PreparedSplineIntersectionPatch> second, double tolerance,
        [NotNullWhen(true)] out SplinePatchSetIntersection? intersection, CancellationToken cancellationToken = default) =>
        TryIntersectSplinePatchSetsCore(first, second, tolerance, null, out intersection, cancellationToken);

    private static bool TryIntersectSplinePatchSetsCore(IReadOnlyList<PreparedSplineIntersectionPatch> first,
        IReadOnlyList<PreparedSplineIntersectionPatch> second, double tolerance, SplinePatchSearchState? state,
        [NotNullWhen(true)] out SplinePatchSetIntersection? intersection, CancellationToken cancellationToken)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ValidateSectionTolerance(tolerance);
        cancellationToken.ThrowIfCancellationRequested();
        intersection = null;
        var firstBoxes = ReadBounds(first, nameof(first), out var firstCells);
        var secondBoxes = ReadBounds(second, nameof(second), out var secondCells);
        if (state is not null)
            (state.FirstBezierCells, state.SecondBezierCells) = (firstCells, secondCells);
        if (firstBoxes.Length == 0 || secondBoxes.Length == 0)
        {
            intersection = new([], [], []);
            return true;
        }

        var settings = ReadSplineTraceSettings(Combine(firstBoxes), Combine(secondBoxes), tolerance);
        if (!settings.IsValid)
            return false;
        var pieces = new List<SplinePatchIntersectionPiece>();
        var points = new List<SurfaceIntersectionTracePoint>();
        var junctions = new List<SurfaceIntersectionTracePoint>();
        for (var i = 0; i < firstBoxes.Length; i++)
        for (var j = 0; j < secondBoxes.Length; j++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (firstBoxes[i].IsDisjointFrom(secondBoxes[j], tolerance + settings.Padding))
                continue;
            state?.StartPair(i, j);
            if (!TryIntersectSplinePair(first[i], second[j], tolerance, state, out var pair, cancellationToken))
                return false;
            if (state is not null)
                state.FittedPiecesBeforeAssembly += pair.Curves.Length;
            foreach (var curve in pair.Curves.Span)
                pieces.Add(new(curve, i, j));
            AddWitnesses(points, pair.Points.Span, i, j, settings.Link);
            AddWitnesses(junctions, pair.Junctions.Span, i, j, settings.Link);
        }

        var curves = JoinFittedPatchPieces(pieces, junctions, settings, cancellationToken);
        intersection = new(curves, points.ToArray(), junctions.ToArray());
        return true;

        Bounds3d[] ReadBounds(IReadOnlyList<PreparedSplineIntersectionPatch> patches, string name, out long cellCount)
        {
            cellCount = 0;
            var bounds = new Bounds3d[patches.Count];
            for (var i = 0; i < bounds.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var patch = patches[i];
                ArgumentNullException.ThrowIfNull(patch, name);
                cellCount += patch.Pieces.Length;
                bounds[i] = patch.Surface.GetControlNetBounds();
            }
            return bounds;
        }

        static Bounds3d Combine(Bounds3d[] boxes)
        {
            var bound = boxes[0];
            foreach (var box in boxes.AsSpan(1))
                bound = bound.Include(box.Min).Include(box.Max);
            return bound;
        }

        static void AddWitnesses(List<SurfaceIntersectionTracePoint> target, ReadOnlySpan<SurfaceIntersectionSample> sites,
            int firstPatch, int secondPatch, double link)
        {
            foreach (var site in sites)
                if (!target.Any(old => site.Point.OffsetFrom(old.Sample.Point).Length < link))
                    target.Add(new(site, firstPatch, secondPatch));
        }
    }

    private static SplinePatchIntersectionCurve[] JoinFittedPatchPieces(List<SplinePatchIntersectionPiece> pieces,
        List<SurfaceIntersectionTracePoint> junctions, SplineTraceSettings settings, CancellationToken cancellationToken)
    {
        // These stations identify adjacency and preserve the direction at each end. The fitted splines
        // themselves are retained, including exact conics and both UV copies of a boundary point.
        var arcs = new ReadOnlyMemory<SurfaceIntersectionTracePoint>[pieces.Count];
        var link = settings.Link;
        for (var i = 0; i < arcs.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var piece = pieces[i];
            var trace = piece.Trace;
            var range = new ParameterInterval(trace.Curve.DomainStart, trace.Curve.DomainEnd);
            var nodes = new SurfaceIntersectionTracePoint[33];
            var diameter = 0d;
            for (var k = 0; k < nodes.Length; k++)
            {
                var t = range.Evaluate((double)k / (nodes.Length - 1));
                var p = trace.Curve.Evaluate(t);
                var a = trace.FirstParameters.Evaluate(t);
                var b = trace.SecondParameters.Evaluate(t);
                nodes[k] = new(new(p, new(a.X, a.Y), new(b.X, b.Y)), piece.FirstPatch, piece.SecondPatch);
                diameter = Math.Max(diameter, p.OffsetFrom(nodes[0].Sample.Point).Length);
            }
            if (diameter * .03125 > 0)
                link = Math.Min(link, diameter * .03125);
            arcs[i] = nodes;
        }
        var assembly = new SplineArcAssembly(junctions.Select(static site => site.Sample.Point).ToArray(),
            link, settings.Resolution, cancellationToken);
        var joined = assembly.JoinFitted(arcs);
        var curves = new SplinePatchIntersectionCurve[joined.Length];
        for (var i = 0; i < curves.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (uses, closed) = joined[i];
            var ordered = new SplinePatchIntersectionPiece[uses.Length];
            for (var j = 0; j < ordered.Length; j++)
            {
                var use = uses[j];
                var piece = pieces[use.Index];
                if (use.Reversed)
                {
                    var trace = piece.Trace;
                    piece = piece with { Trace = trace with
                    {
                        Curve = trace.Curve.Reverse(),
                        FirstParameters = trace.FirstParameters.Reverse(),
                        SecondParameters = trace.SecondParameters.Reverse(),
                    } };
                }
                ordered[j] = piece;
            }
            curves[i] = new(ordered, closed);
        }
        return curves;
    }
}
