// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts heal/heal_data/p3.rs::split_edges_at_seams and the vertices-only merge in topology/face/p4.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The seam findings and vertices-only edit attempted on one face.</summary>
/// <param name="Face">The face in the input snapshot.</param>
/// <param name="Before">The findings before editing the face.</param>
/// <param name="After">The findings in the published snapshot.</param>
/// <param name="AddedEdges">The extra edge segments created by subdivisions.</param>
/// <param name="AddedVertices">The split vertices and any interior vertex that marks a seam corner.</param>
public readonly record struct BrepSeamEdgeRepair(BrepFaceId Face, BrepFaceSeamCheck Before, BrepFaceSeamCheck After,
    ImmutableArray<BrepEdgeId> AddedEdges, ImmutableArray<BrepVertexId> AddedVertices);

/// <summary>The body with subdivided boundary edges and the outcomes for the attempted faces.</summary>
/// <param name="Body">The edited body.</param>
/// <param name="Attempts">The attempts in reverse input face order.</param>
public sealed record BrepSeamEdgeRepairResult(Brep Body, ImmutableArray<BrepSeamEdgeRepair> Attempts);

public sealed partial class Brep
{
    /// <summary>Subdivides boundary edges at the natural seams of periodic faces.</summary>
    /// <param name="cancellationToken">Cancels contact searches or topology editing.</param>
    /// <returns>The edited body and the before and after findings for each attempted face.</returns>
    /// <remarks>U is processed before V on each face. The cuts update every incident trim.
    /// An interior corner of a doubly periodic face becomes a point loop. Faces stay in place,
    /// and missing seam edges can be inserted by a separate face partition.</remarks>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepSeamEdgeRepairResult RepairCrossedBoundarySeams(CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var body = this;
        var attempts = ImmutableArray.CreateBuilder<BrepSeamEdgeRepair>();
        for (var i = _faces.Length - 1; i >= 0; i--)
        {
            var face = new BrepFaceId(i);
            var before = body.CheckHealingSeams(face, cancellationToken);
            if (before.Crossed == SurfaceSeamDirections.None)
                continue;
            var original = body;
            var requested = before.Crossed & ~before.Unmeasured;
            var after = before;
            if ((requested & SurfaceSeamDirections.U) != 0 &&
                body.TrySplitBoundaryAtSeam(face, SurfaceParameterAxis.U, out var u, out var afterU, cancellationToken))
            {
                body = u;
                after = afterU;
            }
            if ((requested & SurfaceSeamDirections.V & after.Crossed) != 0 &&
                body.TrySplitBoundaryAtSeam(face, SurfaceParameterAxis.V, out var v, out var afterV, cancellationToken))
            {
                body = v;
                after = afterV;
            }
            if (!ReferenceEquals(body, original) && original.FindInteriorSeamCorner(face, cancellationToken) is { } point &&
                !body.GetFaceBoundary(body.GetFace(face)).Vertices.Any(id => body.GetVertex(id).Point.OffsetFrom(point).Length <= Tolerance))
            {
                body = body.WithFaceVertexLoops([(face, new(point))], cancellationToken);
                after = body.CheckHealingSeams(face, cancellationToken);
            }
            attempts.Add(new(face, before, after,
                [.. Enumerable.Range(original._edges.Length, body._edges.Length - original._edges.Length).Select(id => new BrepEdgeId(id))],
                [.. Enumerable.Range(original._vertices.Length, body._vertices.Length - original._vertices.Length).Select(id => new BrepVertexId(id))]));
        }
        return new(body, attempts.ToImmutable());
    }

    private Point3d? FindInteriorSeamCorner(BrepFaceId face, CancellationToken token)
    {
        var source = GetFace(face);
        var surface = source.NurbsForm;
        try
        {
            if (ReadRelocationPeriodicAxes(surface) != SurfaceSeamDirections.Both ||
                !TryLiftPeriodicFaceLoops(face, source, out var lifted, token))
                return null;
            var domain = surface.ActiveSurfaceBounds;
            var region = new FaceUvRegion(lifted, lifted.GetFace(face), trimRecoveryTolerance: Tolerance,
                cancellationToken: token, liftedDirections: SurfaceSeamDirections.Both);
            var targetU = domain.U.Min + Math.Round((region.Domain.U.Midpoint - domain.U.Min) / domain.Width) * domain.Width;
            var targetV = domain.V.Min + Math.Round((region.Domain.V.Midpoint - domain.V.Min) / domain.Height) * domain.Height;
            return region.IsInterior(new(targetU, targetV)) ? surface.Evaluate(domain.Min.X, domain.Min.Y) : null;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return null;
        }
    }

    private bool TrySplitBoundaryAtSeam(BrepFaceId face, SurfaceParameterAxis axis, out Brep body, out BrepFaceSeamCheck after,
        CancellationToken token)
    {
        body = this;
        after = default;
        try
        {
            var source = GetFace(face);
            var surface = source.NurbsForm;
            var fixedU = axis == SurfaceParameterAxis.U;
            var fixedValue = fixedU ? surface.DomainU.Start : surface.DomainV.Start;
            var seam = fixedU ? surface.CreateIsoCurveAtU(fixedValue) : surface.CreateIsoCurveAtV(fixedValue);
            var contacts = new List<BrepFaceSeamContact>();
            foreach (var id in GetFaceBoundary(source).Edges)
            {
                token.ThrowIfCancellationRequested();
                var edge = GetEdge(id);
                if (edge.Interval.Length != 0 && !TryReadSeamEdgeContacts(id, edge, seam, fixedU, fixedValue, contacts))
                    return false;
            }
            if (contacts.Count == 0)
                return false;

            var vertices = new List<BrepVertex>(_vertices);
            var cuts = new Dictionary<BrepEdgeId, List<(double Parameter, BrepVertexId Vertex)>>();
            foreach (var contact in contacts.OrderBy(hit => fixedU ? hit.SurfaceParameters.Y : hit.SurfaceParameters.X)
                         .ThenBy(hit => hit.Edge.Index).ThenBy(hit => hit.EdgeParameter))
            {
                token.ThrowIfCancellationRequested();
                if (!cuts.TryGetValue(contact.Edge, out var sites))
                    cuts.Add(contact.Edge, sites = []);
                sites.Add((contact.EdgeParameter, new(vertices.Count)));
                vertices.Add(new(contact.Point));
            }
            foreach (var sites in cuts.Values)
                sites.Sort(static (a, b) => a.Parameter.CompareTo(b.Parameter));
            var (split, pieces) = ApplyBoundarySplits(vertices.ToArray(), cuts, token,
                trimContactTolerance: Math.Max(Tolerance, GetFaceGapTolerance(source)));
            if (!split.TryMeasureBoundarySplitJunctions(_vertices.Length, pieces.Values.SelectMany(ids => ids), out var candidate, token))
                return false;
            var check = candidate.CheckHealingSeams(face, token);
            var direction = fixedU ? SurfaceSeamDirections.U : SurfaceSeamDirections.V;
            if (((check.Crossed | check.Unmeasured) & direction) != 0)
                return false;
            body = candidate;
            after = check;
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }
}
