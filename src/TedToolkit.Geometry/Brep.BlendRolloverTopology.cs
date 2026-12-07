// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the corner contact in fillet_geom/p1.rs and the divide edge in fillet_geom/p3.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A non-tangent rollover contact and the installed vertex on the original corner edge.</summary>
/// <param name="Body">The edited snapshot.</param>
/// <param name="Contact">The intersection in the original edge and blend charts.</param>
/// <param name="Vertex">The split or reused vertex in the edited body.</param>
/// <param name="FollowingEdge">The edge piece after an interior cut, in intrinsic parameter order.</param>
public sealed record BrepBlendCliffCornerCut(Brep Body, CliffRolloverCrossing Contact,
    BrepVertexId Vertex, BrepEdgeId? FollowingEdge);

/// <summary>The two blend faces and their shared transverse section.</summary>
/// <param name="Body">The partitioned snapshot.</param>
/// <param name="NewFace">The new fragment. The original face ID identifies the other fragment.</param>
/// <param name="Section">The edge shared by the two fragments.</param>
public sealed record BrepBlendFaceDivision(Brep Body, BrepFaceId NewFace, BrepEdgeId Section);

public sealed partial class Brep
{
    /// <summary>Resolves a non-tangent rollover corner and installs its contact on the target edge.</summary>
    /// <param name="blend">The active blend surface being trimmed.</param>
    /// <param name="step">A scheduled step with a corner occurrence and a non-tangent side hit.</param>
    /// <param name="cut">The updated topology and contact on success.</param>
    /// <param name="tolerance">The positive finite model-space intersection tolerance.</param>
    /// <param name="cancellationToken">Cancels the contact calculation and topology edit.</param>
    /// <returns>True when the first blend intersection in the edge curve's natural domain lies on the modeled edge.</returns>
    /// <remarks>The corner occurrence determines the intersection edge. An interior contact splits all incident trims
    /// and the original edge ID keeps the piece at the lower parameter. A contact at an existing endpoint reuses its vertex.</remarks>
    /// <exception cref="ArgumentNullException">The blend surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance or scheduled corner occurrence is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryCutBlendCliffCorner(BSplineSurface blend, BlendRolloverStep step,
        [NotNullWhen(true)] out BrepBlendCliffCornerCut? cut, double tolerance = 1e-6,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(blend);
        ValidateBlendRolloverTolerance(tolerance);
        cancellationToken.ThrowIfCancellationRequested();
        cut = null;
        if (step.Next.Corner is not { } corner || !NeedsCliffContact(step.First) && !NeedsCliffContact(step.Second))
            return false;
        if (!IsValidRolloverOccurrence(corner.Use))
            throw new ArgumentOutOfRangeException(nameof(step));
        var face = GetFace(corner.Use.Face);
        if (GetLoop(face.Loops[corner.Use.LoopIndex]).GetTrim(corner.Use.TrimIndex).Edge is not { } edgeId)
            return false;
        var edge = GetEdge(edgeId);
        if (edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
            corner.Vertex != start && corner.Vertex != end)
            return false;
        try
        {
            if (!TryReadCliffCrossing(edgeId, blend, tolerance, cancellationToken, out var contact) ||
                !edge.Interval.Contains(contact.EdgeParameter))
                return false;
            if (contact.EdgeParameter == edge.Interval.Min || contact.EdgeParameter == edge.Interval.Max)
            {
                var endpoint = contact.EdgeParameter == edge.Interval.Min ? start : end;
                if (GetVertex(endpoint).Point.OffsetFrom(contact.Point).Length > Math.Max(tolerance, edge.Tolerance))
                    return false;
                cut = new(this, contact, endpoint, null);
                return true;
            }

            var vertex = new BrepVertexId(_vertices.Length);
            var (body, pieces) = ApplyBoundarySplits([.. _vertices, new(contact.Point) { Tolerance = edge.Tolerance }],
                new() { [edgeId] = [(contact.EdgeParameter, vertex)] }, cancellationToken, preserveMatchedTrimParameters: true);
            cut = new(body, contact, vertex, pieces[edgeId][1]);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    /// <summary>Divides a retained round face at a recovered pair of rail contacts.</summary>
    /// <param name="roundFace">The round face in this snapshot.</param>
    /// <param name="contacts">The shared center and the two contacts on the face's bounding rails.</param>
    /// <param name="division">The new snapshot, added face and shared section on success.</param>
    /// <param name="tolerance">The positive finite model-space allowance for the section and boundary contacts.</param>
    /// <param name="cancellationToken">Cancels the section calculation and topology edit.</param>
    /// <returns>True when the intervening section divides the face between the two rails.</returns>
    /// <remarks>An exact circular trace is used when it matches the existing surface. Otherwise the section is traced
    /// on the retained round in the plane of the two contact radii. Both rail edges and their incident trims are split at
    /// the section ends as needed.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryDivideRoundFaceAtRailContacts(BrepFaceId roundFace, BrepBlendSectionContacts contacts,
        [NotNullWhen(true)] out BrepBlendFaceDivision? division, double tolerance = 1e-6,
        CancellationToken cancellationToken = default)
    {
        var face = RequireFaceForQuery(roundFace);
        ValidateBlendRolloverTolerance(tolerance);
        cancellationToken.ThrowIfCancellationRequested();
        division = null;
        var a = contacts.First.Point;
        var b = contacts.Second.Point;
        var center = contacts.OffsetCenter;
        if (!a.IsFinite || !b.IsFinite || !center.IsFinite || contacts.First.Face == contacts.Second.Face ||
            contacts.First.Face == roundFace || contacts.Second.Face == roundFace)
            return false;
        _ = RequireFaceForQuery(contacts.First.Face);
        _ = RequireFaceForQuery(contacts.Second.Face);
        var firstRadius = a.OffsetFrom(center);
        var secondRadius = b.OffsetFrom(center);
        if (Math.Abs(firstRadius.Length - secondRadius.Length) > tolerance ||
            !firstRadius.TryNormalizeDirection(out var axis) ||
            !axis.Cross(secondRadius).TryNormalizeDirection(out var normal))
            return false;

        try
        {
            var surface = face.Surface;
            var domain = surface.ActiveSurfaceBounds;
            BSplineCurve spatial;
            CurveOnSurface trace;
            if (ExactRoundBuilder.TryReadRoundSkinSection(center, a, b, out var arc) &&
                ReadCutterTrace(face, arc, arc, tolerance, cancellationToken) is { } exact)
            {
                spatial = arc;
                trace = exact;
            }
            else
            {
                var plane = new PlanarSurface3d(center, axis, normal.Cross(axis));
                if (!SurfaceIntersections.TryTraceSurfacePlaneSection(surface, domain, plane, a, b, out var section,
                        tolerance: tolerance / 4, cancellationToken: cancellationToken))
                    return false;
                spatial = section.Curve;
                trace = new(surface, section.SurfaceParameters);
            }

            var parts = ClassifyFaceCurve(roundFace, trace, tolerance, cancellationToken).Intervals;
            if (parts.Length != 1 || parts[0].Midpoint.Classification.Location != BrepFacePointLocation.Interior)
                return false;
            var part = parts[0];
            if (!IsRail(part.Start.Classification, contacts.First.Face) ||
                !IsRail(part.End.Classification, contacts.Second.Face) ||
                spatial.Evaluate(part.Start.Parameter).OffsetFrom(a).Length > tolerance ||
                spatial.Evaluate(part.End.Parameter, SplineKnotSide.Left).OffsetFrom(b).Length > tolerance)
                return false;
            if (InstallTrimSection(roundFace, spatial, trace, part, tolerance, cancellationToken) is not
                { NewFace: { } newFace } divided)
                return false;
            division = new(divided.Body, newFace, divided.Edge);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException)
        {
            return false;
        }

        bool IsRail(BrepFaceUvClassification contact, BrepFaceId support)
        {
            if (contact.Edge is { } edge)
                return HasSupport(edge, support);
            if (contact.Vertex is not { } vertex)
                return false;
            foreach (var loopId in face.Loops)
            foreach (var use in GetLoop(loopId).Edges)
            {
                var candidate = GetEdge(use.Edge);
                if ((candidate.StartVertex == vertex || candidate.EndVertex == vertex) && HasSupport(use.Edge, support))
                    return true;
            }
            return false;
        }

        bool HasSupport(BrepEdgeId edge, BrepFaceId support)
        {
            foreach (var use in GetRadialEdgeUses(edge))
                if (use.Face == support)
                    return true;
            return false;
        }
    }

    private static void ValidateBlendRolloverTolerance(double tolerance)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
    }
}
