// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the side loop in process_full_roll_over and the original-edge branch of trim_cliff_rails.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>The contact shared by two successive sections of a cliff rollover rail.</summary>
/// <param name="Edge">The original edge separating the two side faces.</param>
/// <param name="EdgeParameter">The intrinsic parameter of the first contact on that edge's supporting curve.</param>
/// <param name="Point">The common model-space endpoint of the two sections, within the requested tolerance.</param>
/// <param name="BlendParameters">The contact in the blend surface's chart.</param>
public readonly record struct CliffRolloverCrossing(BrepEdgeId Edge, double EdgeParameter, Point3d Point, Point2d BlendParameters);

/// <summary>A directed rollover section on a single side face.</summary>
/// <param name="SideFace">The side face in the original body.</param>
/// <param name="Section">The spatial curve with synchronized trims in the blend and side charts, in that order.</param>
public readonly record struct CliffRolloverRailSegment(BrepFaceId SideFace, SplineSurfaceIntersectionCurve Section);

/// <summary>A directed rail over a contiguous run of side supports.</summary>
/// <param name="Segments">The sections in traversal order.</param>
/// <param name="Crossings">The shared contacts in traversal order. Contact i joins sections i and i + 1.</param>
public sealed record CliffRolloverRail(ImmutableArray<CliffRolloverRailSegment> Segments,
    ImmutableArray<CliffRolloverCrossing> Crossings);

public sealed partial class Brep
{
    /// <summary>Builds a cliff rollover rail along a classified run of a guide face's boundary.</summary>
    /// <param name="blend">The blend surface over its active chart.</param>
    /// <param name="firstBoundaryUse">The first occurrence of a guide edge, in the original body.</param>
    /// <param name="boundaryEdgeCount">The number of consecutive guide trims to traverse.</param>
    /// <param name="start">The processed start point on the first side support.</param>
    /// <param name="end">The processed end point on the last side support.</param>
    /// <param name="rail">The directed sections and their shared contacts on success.</param>
    /// <param name="reverseBoundary">Whether to traverse the guide loop against its natural direction.</param>
    /// <param name="tolerance">The finite positive allowance in model space.</param>
    /// <param name="cancellationToken">Cancels the traversal and intersection searches.</param>
    /// <returns>True if every guide edge has a side support and all sections can be joined in order.</returns>
    /// <remarks>
    /// Uses the original side surfaces over their active spline charts. Guide edges must have two incident
    /// faces and successive side faces must share the crossing edge at the guide corner. For a bounded
    /// crossing curve, the first contact is selected in its intrinsic parameter order over its natural
    /// interval. An unbounded crossing curve uses its modeled interval.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The blend is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The guide occurrence, count, or tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">An endpoint is nonfinite.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryCreateCliffRolloverRail(BSplineSurface blend, BrepEdgeUseReference firstBoundaryUse, int boundaryEdgeCount,
        Point3d start, Point3d end, [NotNullWhen(true)] out CliffRolloverRail? rail, bool reverseBoundary = false,
        double tolerance = 1e-6, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(blend);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (!start.IsFinite)
            throw new ArgumentException("The start point must be finite.", nameof(start));
        if (!end.IsFinite)
            throw new ArgumentException("The end point must be finite.", nameof(end));

        rail = null;
        if (!TryReadCliffBoundary(firstBoundaryUse, boundaryEdgeCount, reverseBoundary, closed: false, cancellationToken, out var sides))
            return false;

        try
        {
            var contacts = ImmutableArray.CreateBuilder<CliffRolloverCrossing>(sides.Length - 1);
            for (var i = 0; i < sides.Length - 1; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var id = sides[i].Crossing!.Value;
                if (!TryReadCliffCrossing(id, blend, tolerance, cancellationToken, out var crossing))
                    return false;
                contacts.Add(crossing);
            }

            var sections = ImmutableArray.CreateBuilder<CliffRolloverRailSegment>(sides.Length);
            var from = start;
            for (var i = 0; i < sides.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var side = GetFace(sides[i].Face).NurbsForm;
                var to = i == contacts.Count ? end : contacts[i].Point;
                if (!TrySectionCliffRail(blend, side, from, to, tolerance, cancellationToken, out var section))
                    return false;
                sections.Add(new(sides[i].Face, section));
                from = to;
            }
            rail = new(sections.MoveToImmutable(), contacts.MoveToImmutable());
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private readonly record struct CliffBoundarySide(BrepFaceId Face, BrepEdgeId Edge,
        BrepVertexId? From, BrepVertexId? To, BrepEdgeId? Crossing);

    private bool TryReadCliffCrossing(BrepEdgeId id, BSplineSurface blend, double tolerance,
        CancellationToken cancellationToken, out CliffRolloverCrossing crossing)
    {
        crossing = default;
        var edge = GetEdge(id);
        var source = edge.Curve;
        var range = double.IsFinite(source.DomainStart) && double.IsFinite(source.DomainEnd)
            ? new ParameterInterval(source.DomainStart, source.DomainEnd) : edge.Interval;
        if (!(range.Length > 0 && double.IsFinite(range.Length)))
            return false;
        var curve = source is BSplineCurve or Line3d or LineSegment3d ? source :
            BrepCurveGeometry.ReadExactAffineSpline(source, range)?.Reparameterize(range);
        if (curve is null ||
            !ExactRoundBuilder.TryGetFirstRolloverContact(blend, curve, range, tolerance, cancellationToken, out var hit))
            return false;
        crossing = new(id, hit.Parameter, hit.Point, hit.Parameters);
        return true;
    }

    private bool TryReadCliffBoundary(BrepEdgeUseReference firstBoundaryUse, int boundaryEdgeCount, bool reverseBoundary,
        bool closed, CancellationToken cancellationToken, [NotNullWhen(true)] out CliffBoundarySide[]? sides)
    {
        sides = null;
        if ((uint)firstBoundaryUse.Face.Index >= (uint)_faces.Length)
            throw new ArgumentOutOfRangeException(nameof(firstBoundaryUse));
        var guideLoops = GetFace(firstBoundaryUse.Face).Loops;
        if ((uint)firstBoundaryUse.LoopIndex >= (uint)guideLoops.Length)
            throw new ArgumentOutOfRangeException(nameof(firstBoundaryUse));
        var guide = GetLoop(guideLoops[firstBoundaryUse.LoopIndex]);
        var index = firstBoundaryUse.TrimIndex;
        if ((uint)index >= (uint)guide.TrimCount || guide.GetTrim(index).IsReversed != firstBoundaryUse.IsUpper)
            throw new ArgumentOutOfRangeException(nameof(firstBoundaryUse));
        if (boundaryEdgeCount < 1 || boundaryEdgeCount > guide.TrimCount)
            throw new ArgumentOutOfRangeException(nameof(boundaryEdgeCount));
        if (closed && boundaryEdgeCount != guide.TrimCount)
            return false;
        cancellationToken.ThrowIfCancellationRequested();

        var run = new CliffBoundarySide[boundaryEdgeCount];
        for (var i = 0; i < run.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var trim = guide.GetTrim(index);
            if (trim.Edge is not { } guideEdge)
                return false;
            var radial = GetRadialEdgeUses(guideEdge);
            var current = firstBoundaryUse with { TrimIndex = index, IsUpper = trim.IsReversed };
            var guideIndex = radial.IndexOf(current);
            if (radial.Length != 2 || guideIndex < 0 || radial[1 - guideIndex].Face == current.Face)
                return false;
            var side = radial[1 - guideIndex];
            var guideReversed = trim.IsReversed ^ reverseBoundary;
            var edge = GetEdge(guideEdge);
            var from = guideReversed ? edge.EndVertex : edge.StartVertex;
            var to = guideReversed ? edge.StartVertex : edge.EndVertex;
            BrepEdgeId? crossing = null;
            if (closed || i + 1 < run.Length)
            {
                // The side loop travels against the guide. Its predecessor ends at the shared guide corner.
                var reverseSide = side.IsUpper == guideReversed;
                var sideLoop = GetLoop(GetFace(side.Face).Loops[side.LoopIndex]);
                var predecessor = PreviousOrNext(side.TrimIndex, sideLoop.TrimCount, reverseSide);
                if (to is null || sideLoop.GetTrim(predecessor).Edge is not { } id)
                    return false;
                var crossingEdge = GetEdge(id);
                if (crossingEdge.StartVertex != to && crossingEdge.EndVertex != to)
                    return false;
                crossing = id;
            }
            run[i] = new(side.Face, guideEdge, from, to, crossing);
            index = PreviousOrNext(index, guide.TrimCount, !reverseBoundary);
        }

        for (var i = 0; i < (closed ? run.Length : run.Length - 1); i++)
        {
            var first = run[i];
            var second = run[(i + 1) % run.Length];
            var neighbors = GetRadialEdgeUses(first.Crossing!.Value);
            if (first.Face == second.Face || neighbors.Length != 2 ||
                !(neighbors[0].Face == first.Face && neighbors[1].Face == second.Face ||
                  neighbors[1].Face == first.Face && neighbors[0].Face == second.Face))
                return false;
        }
        sides = run;
        return true;

        static int PreviousOrNext(int index, int count, bool next) =>
            next ? (index + 1) % count : (index + count - 1) % count;
    }

    private static bool TrySectionCliffRail(BSplineSurface blend, BSplineSurface side, Point3d from, Point3d to,
        double tolerance, CancellationToken cancellationToken, [NotNullWhen(true)] out SplineSurfaceIntersectionCurve? section)
    {
        section = null;
        var candidates = SurfaceIntersections.IntersectSplines(blend, blend.ActiveSurfaceBounds,
            side, side.ActiveSurfaceBounds, tolerance);
        if (!candidates.TrySelectPath(new(Start: from, End: to), out var path, tolerance, cancellationToken) ||
            path.Pieces.Length != 1)
            return false;
        var selected = path.Pieces[0];
        var curve = selected.Curve;
        if (curve.Evaluate(curve.DomainStart).OffsetFrom(from).Length > tolerance ||
            curve.Evaluate(curve.DomainEnd).OffsetFrom(to).Length > tolerance)
            return false;
        section = selected;
        return true;
    }
}
