// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the trim-side path in fillet_solver/p5/recovery.rs and trim_cliff_rails in fillet_geom/p5.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Traces and inserts the part of a blend that cuts around a non-tangent corner.</summary>
    /// <param name="blend">The bounded blend surface that reaches the participating corner edges.</param>
    /// <param name="step">The scheduled side hit and the pending corner walk.</param>
    /// <param name="body">The closed solid with the corner replaced on success.</param>
    /// <param name="tolerance">The positive finite distance tolerance for contacts, trim checks and sewing.</param>
    /// <param name="cancellationToken">Cancels tracing and insertion.</param>
    /// <returns>True when the side supports can be trimmed and the blend closes the resulting opening.</returns>
    /// <remarks>This is the trim mode for a local cliff corner on a manifold solid. Walks the incident faces in radial
    /// order, finds the first intrinsic blend contact on each corner edge, and traces between contacts on each side.
    /// Every contact must be strictly inside its original edge. The fragment containing the old corner is removed
    /// from each split face. The remaining fragments keep their original supports.</remarks>
    /// <exception cref="ArgumentNullException">The blend is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The corner occurrence or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryReplaceBlendCliffCornerByTrimming(BSplineSurface blend, BlendRolloverStep step,
        [NotNullWhen(true)] out Brep? body, double tolerance = 1e-6, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(blend);
        if (!(tolerance > 0 && tolerance <= SurfaceParameterCurves.MaximumTolerance && tolerance / 100 > 0))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();
        body = null;
        if (!IsManifoldSolid || step.Next.Corner is not { } corner ||
            !NeedsCliffContact(step.First) && !NeedsCliffContact(step.Second))
            return false;
        if (!IsValidRolloverOccurrence(corner.Use))
            throw new ArgumentOutOfRangeException(nameof(step));

        try
        {
            if (!TryReadCliffCornerFan(corner, cancellationToken, out var crossings) ||
                !IncludesSide(step.First) && !IncludesSide(step.Second))
                return false;
            var contacts = new Point3d[crossings.Count];
            for (var i = 0; i < contacts.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var id = crossings[i].Edge;
                var range = GetEdge(id).Interval;
                if (!TryReadCliffCrossing(id, blend, tolerance, cancellationToken, out var hit) ||
                    !(hit.EdgeParameter > range.Min && hit.EdgeParameter < range.Max))
                    return false;
                contacts[i] = hit.Point;
            }

            var divided = this;
            var boundary = new SurfaceParameterEdgeUse[contacts.Length];
            var discard = new BrepFaceId[contacts.Length];
            var faceTolerance = Math.Max(Tolerance, tolerance);
            for (var i = 0; i < contacts.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var j = (i + 1) % contacts.Length;
                // Crossing j is read in the face reached after crossing i's radial pair.
                var face = crossings[j].Use.Face;
                var surface = divided.GetFace(face).Surface;
                if (TraceSegmentedCliffRail(blend, surface, contacts[i], contacts[j], tolerance, cancellationToken) is not { } rail ||
                    divided.SplitFaceByTraces(face, new List<FaceCutGuide> { new(rail.Curve, new(surface, rail.SideParameters)) },
                        faceTolerance, cancellationToken) is not { } split || split.Regions.Length != 2)
                    return false;
                var a = HasCliffCorner(split.Body, split.Regions[0].Face, corner.Vertex);
                var b = HasCliffCorner(split.Body, split.Regions[1].Face, corner.Vertex);
                if (a == b)
                    return false;
                discard[i] = split.Regions[a ? 0 : 1].Face;
                divided = split.Body;
                boundary[i] = CliffUse(rail.Curve, rail.BlendParameters);
            }

            if (!TryBuildCliffSheet(blend, boundary, tolerance, cancellationToken, out var cap) ||
                !cap.CertifyTrimmedSurfaceLifts(tolerance, cancellationToken))
                return false;
            var retained = divided.RemoveFaces(discard, cancellationToken);
            return TryCloseCliffOpening(retained, cap, boundary.Length, tolerance, cancellationToken, out body);

            bool IncludesSide(BlendRolloverSideChoice side) =>
                NeedsCliffContact(side) && crossings.Exists(item => item.Edge == side.Edge);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static (BSplineCurve Curve, BSplineCurve BlendParameters, BSplineCurve SideParameters)? TraceSegmentedCliffRail(
        BSplineSurface blend, BSplineSurface side, Point3d from, Point3d to, double tolerance, CancellationToken cancellationToken)
    {
        if (SurfaceParameterCurves.TryReadAffinePatch(side, relativeTolerance: 0) is { } plane)
        {
            if (SurfaceParameterCurves.TryReadAffinePatch(blend, relativeTolerance: 0) is { } blendPlane)
            {
                // Keep affine sections linear in both trim charts. Fitting a path on a line can add duplicate spans.
                var chartA = new SurfaceProjector(blendPlane);
                var chartB = new SurfaceProjector(plane);
                if (to.OffsetFrom(from).Length <= tolerance ||
                    !chartA.TryProject(from, out var a0, tolerance) || !chartA.TryProject(to, out var a1, tolerance) ||
                    !chartB.TryProject(from, out var b0, tolerance) || !chartB.TryProject(to, out var b1, tolerance))
                    return null;
                return (new LineSegment3d(from, to).ToBSplineCurve(), Line(a0.Parameters, a1.Parameters), Line(b0.Parameters, b1.Parameters));
            }
            if (SurfaceIntersections.TryTraceSurfacePlaneSection(blend, blend.ActiveSurfaceBounds, plane, from, to,
                    out var trace, tolerance: tolerance / 10, cancellationToken: cancellationToken))
                return (trace.Curve, trace.SurfaceParameters, trace.PlaneParameters);
        }
        return TrySectionCliffRail(blend, side, from, to, tolerance, cancellationToken, out var section)
            ? (section.Curve, section.FirstParameters, section.SecondParameters) : null;

        static BSplineCurve Line(Point2d a, Point2d b) =>
            new LineSegment3d(new(a.X, a.Y, 0), new(b.X, b.Y, 0)).ToBSplineCurve();
    }

    private bool TryReadCliffCornerFan(BlendRolloverCornerWalk corner, CancellationToken cancellationToken,
        out List<(BrepEdgeUseReference Use, BrepEdgeId Edge)> crossings)
    {
        crossings = [];
        var seen = new HashSet<BrepEdgeId>();
        var walk = corner;
        do
        {
            cancellationToken.ThrowIfCancellationRequested();
            var use = walk.Use;
            var trim = GetLoop(GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            if (trim.Edge is not { } edge || !seen.Add(edge))
                return false;
            var entity = GetEdge(edge);
            if (entity.StartVertex != corner.Vertex && entity.EndVertex != corner.Vertex)
                return false;
            crossings.Add((use, edge));
            if (!TryStepRolloverCorner(use, walk.ReverseLoop, out walk, out _) || walk.Vertex != corner.Vertex)
                return false;
        } while (walk != corner);

        return crossings.Count >= 3 && crossings.Select(part => part.Use.Face).Distinct().Count() == crossings.Count;
    }

    private static bool HasCliffCorner(Brep body, BrepFaceId fragment, BrepVertexId corner)
    {
        foreach (var id in body.GetFaceEdgeIds(fragment))
        {
            var edge = body.GetEdge(id);
            if (edge.StartVertex == corner || edge.EndVertex == corner)
                return true;
        }
        return false;
    }

    private static bool NeedsCliffContact(BlendRolloverSideChoice choice) => choice.Edge.HasValue && !choice.IsTangent;
}
