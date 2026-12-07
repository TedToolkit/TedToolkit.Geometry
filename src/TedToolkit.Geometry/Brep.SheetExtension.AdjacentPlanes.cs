// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep/side_extend.rs and its dispatch from solidcore-ops/src/extend.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A face of the source sheet and the face that continues it.</summary>
public readonly record struct BrepSheetFaceContinuation(BrepFaceId Source, BrepFaceId Result);

/// <summary>A source edge and its continuation, which may share a seam with another face.</summary>
/// <param name="Source">The edge in the source sheet.</param>
/// <param name="Result">The edge in the result, or null if it has no counterpart.</param>
public readonly record struct BrepSheetSideEdgeContinuation(BrepEdgeId Source, BrepEdgeId? Result);

/// <summary>A sheet extended across a spline face and its adjacent planes.</summary>
/// <param name="Status">The geometric outcome of the continuation.</param>
/// <param name="Body">The new sheet on success, or null on a distance refusal.</param>
/// <param name="Faces">The source faces and their continuations.</param>
/// <param name="Edges">The source edges and their continuations.</param>
/// <param name="WorkableDistance">A shorter distance established on refusal, when available.</param>
public sealed record BrepSheetSideExtension(CertifiedSurfaceExtensionStatus Status, Brep? Body,
    ImmutableArray<BrepSheetFaceContinuation> Faces, ImmutableArray<BrepSheetSideEdgeContinuation> Edges,
    double? WorkableDistance = null);

public sealed partial class Brep
{
    /// <summary>Continues a complete side across a spline face and the planar faces beside it.</summary>
    /// <param name="face">The face picked on the source sheet. It may be the spline face or an adjacent plane.</param>
    /// <param name="edge">The boundary edge on the selected face along the side to extend.</param>
    /// <param name="distance">The finite positive distance measured at the midpoint of the spline face's side.</param>
    /// <param name="continuation">Natural, tangent, or curvature continuation of the spline surface.</param>
    /// <param name="cancellationToken">Cancels selection, face construction, and validation.</param>
    /// <returns>The resulting sheet and topology correspondence, or a certified distance refusal.</returns>
    /// <remarks>Each adjacent plane grows until its boundary meets the new corner of the spline face.
    /// Each seam stays one edge. A tapered sheet may move its planar corners by different distances.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A topology ID, the distance, or the continuation is invalid.</exception>
    /// <exception cref="ArgumentException">The edge does not belong to the selected face.</exception>
    /// <exception cref="NotSupportedException">The side does not establish a whole spline boundary adjoining only the given planes.</exception>
    public BrepSheetSideExtension ExtendSheetSide(BrepFaceId face, BrepEdgeId edge, double distance,
        CertifiedSurfaceContinuation continuation = CertifiedSurfaceContinuation.Natural, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!(double.IsFinite(distance) && distance > 0))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (continuation is not (CertifiedSurfaceContinuation.Natural or CertifiedSurfaceContinuation.Tangent or CertifiedSurfaceContinuation.Curvature))
            throw new ArgumentOutOfRangeException(nameof(continuation));
        var pickedFace = RequireFaceForQuery(face);
        RequireEdgeForQuery(edge);
        if (!ReadAllSheetEdges(pickedFace).Contains(edge))
            throw new ArgumentException("The selected face must use the edge.", nameof(edge));
        if (!IsSheet)
            throw new NotSupportedException("Continuation across adjacent faces requires a sheet.");

        var allowance = 10 * Math.Max(Tolerance, 1e-9);
        var (curved, picked) = ReadCurvedSheetSide(face, edge, allowance);
        var entity = GetFace(curved);
        if (entity.SurfaceLabel is not null || entity.ProceduralBlend is not null || entity.ProceduralSweep is not null ||
            entity.Loops.Length != 1 || entity.NurbsForm.ActiveSurfaceBounds != entity.Surface.ActiveSurfaceBounds)
            throw new NotSupportedException("The curved face must use the whole rectangle of one spline support.");
        var surface = entity.Surface;
        var domain = surface.ActiveSurfaceBounds;
        var edges = ReadOuterSheetEdges(entity);
        var side = ReadCurveSide();
        var wings = new List<SheetPlanarNeighbor>();
        var acrossU = side is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MaximumU;
        SurfaceBoundarySides[] across = acrossU ? [SurfaceBoundarySides.MinimumV, SurfaceBoundarySides.MaximumV] :
            [SurfaceBoundarySides.MinimumU, SurfaceBoundarySides.MaximumU];
        foreach (var boundary in across)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (FindSheetSideEdge(surface, domain, boundary, edges, allowance) is not { } seam)
                continue;
            var faces = ReadIncidentSheetFaces(seam);
            faces.Remove(curved);
            if (faces.Count == 0)
                continue;
            if (faces.Count != 1 || !IsPlanarSheetFace(GetFace(faces[0])))
                throw new NotSupportedException("A continuation seam must be shared with just one planar face.");
            var neighbor = faces[0];
            if (wings.Any(wing => wing.Face == neighbor))
                throw new NotSupportedException("The same plane meets both ends of the curved side.");
            var corner = SheetContinuationCorner(surface, domain, side, boundary);
            var border = FindSheetCornerEdge(neighbor, seam, corner, allowance);
            wings.Add(new(boundary, neighbor, border, seam));
        }
        if (_faces.Length != wings.Count + 1)
            throw new NotSupportedException("The source has faces beyond the spline face and the planes beside its side.");

        var extension = surface.ExtendBoundaryByCertifiedDistance(domain, distance, side, continuation);
        if (extension.Status != CertifiedSurfaceExtensionStatus.Extended)
            return new(extension.Status, null, [], [], extension.WorkableDistance);
        cancellationToken.ThrowIfCancellationRequested();
        var spline = (BSplineSurface)extension.Surface!;
        var splineSheet = BrepPrimitives.CreateSurfaceSheetCore(spline, null, null, Tolerance, entity.FirstSideIsReversed,
            entity.MassAttribute, out var outputSides);
        var mappedEdges = new Dictionary<BrepEdgeId, BrepEdgeId>();
        for (var i = 0; i < outputSides.Length; i++)
            if (outputSides[i] is { } newEdge && FindSheetSideEdge(surface, domain, BrepPrimitives.SheetBoxSides[i], edges, allowance) is { } old)
                mappedEdges.TryAdd(old, newEdge);
        var parts = new List<SheetSideContinuationPart> { new(curved, splineSheet, mappedEdges) };
        foreach (var wing in wings)
        {
            var corner = SheetContinuationCorner(spline, extension.Domain, side, wing.Side);
            var grown = ExtendPlanarTrimThrough(wing.Face, wing.Edge, corner, cancellationToken);
            var planarEdges = grown.Edges.ToDictionary(item => item.Source, item => item.Result);
            if (!mappedEdges.TryGetValue(wing.Seam, out var roofSeam) || !planarEdges.TryGetValue(wing.Seam, out var wallSeam))
                throw new NotSupportedException("A continued face lost its shared seam.");
            var compatible = PreparePlanarContinuationSeam(grown.Body, wallSeam, splineSheet.GetEdge(roofSeam));
            parts.Add(new(wing.Face, compatible, planarEdges));
        }
        return SewContinuedSheetSide(parts, cancellationToken);

        SurfaceBoundarySides ReadCurveSide()
        {
            SurfaceBoundarySides[] sides = [SurfaceBoundarySides.MinimumU, SurfaceBoundarySides.MaximumU,
                SurfaceBoundarySides.MinimumV, SurfaceBoundarySides.MaximumV];
            foreach (var candidate in sides)
            {
                var all = true;
                foreach (var fraction in new[] { 0d, .5, 1d })
                {
                    var point = ReadSheetSidePoint(surface, domain, candidate, fraction);
                    all &= ClosestPointOnEdge(picked, point, allowance) is { } hit && hit.Distance <= allowance;
                }
                if (all)
                    return candidate;
            }
            throw new NotSupportedException("The edge must span a full side of the spline rectangle.");
        }
    }

    private Brep PreparePlanarContinuationSeam(Brep wall, BrepEdgeId seam, BrepEdge shared)
    {
        var original = wall.GetEdge(seam);
        var (start, end) = wall.ReadSheetEdgeEnds(seam);
        var first = shared.Curve.Evaluate(shared.Interval.Min);
        var last = shared.Curve.Evaluate(shared.Interval.Max, SplineKnotSide.Left);
        var forwards = Math.Max(first.OffsetFrom(start).Length, last.OffsetFrom(end).Length);
        var backwards = Math.Max(first.OffsetFrom(end).Length, last.OffsetFrom(start).Length);
        if (Math.Min(forwards, backwards) > Tolerance)
            throw new NotSupportedException("The continued ends of a seam are separated.");
        if (!IsStraightTrim(original) || !IsStraightTrim(shared))
            return wall;

        // Both faces reference one modeled spline. The planar trim is its affine projection
        // over the same parameter interval, including any knots added by continuation.
        var face = wall._faces[0];
        var uv = ProjectControlBoundary(shared, face.Plane!, face.Surface.ActiveSurfaceBounds, seam);
        var flip = backwards < forwards;
        var edges = (BrepEdge[])wall._edges.Clone();
        edges[seam.Index] = shared with
        {
            StartVertex = flip ? original.EndVertex : original.StartVertex,
            EndVertex = flip ? original.StartVertex : original.EndVertex,
            MassAttribute = original.MassAttribute,
        };
        var loops = Array.ConvertAll(wall._loops, loop =>
        {
            var trims = new BrepTrim[loop.TrimCount];
            for (var i = 0; i < trims.Length; i++)
            {
                var trim = loop.GetTrim(i);
                trims[i] = trim.Edge == seam ? trim with { ParameterCurve = uv, IsReversed = trim.IsReversed ^ flip } : trim;
            }
            return new BrepLoop(trims, loop.Vertex);
        });
        return new(wall._vertices, edges, loops, wall._faces, wall._shells, wall._regions, Tolerance);
    }

    private (BrepFaceId Face, BrepEdgeId Edge) ReadCurvedSheetSide(BrepFaceId face, BrepEdgeId picked, double allowance)
    {
        var entity = GetFace(face);
        if (!IsPlanarSheetFace(entity))
            return (face, picked);

        var ends = ReadSheetEdgeEnds(picked);
        (BrepFaceId Face, BrepEdgeId Seam, Point3d Corner)? found = null;
        foreach (var seam in ReadAllSheetEdges(entity))
        {
            if (seam == picked)
                continue;
            foreach (var other in ReadIncidentSheetFaces(seam))
            {
                if (other == face || IsPlanarSheetFace(GetFace(other)))
                    continue;
                var (a, b) = ReadSheetEdgeEnds(seam);
                var corner = TouchesPicked(a) ? a : TouchesPicked(b) ? b : (Point3d?)null;
                if (!corner.HasValue)
                    continue;
                if (found.HasValue)
                    throw new NotSupportedException("The planar edge joins more than one curved continuation.");
                found = (other, seam, corner.Value);
            }
        }
        if (found is not { } hit)
            throw new NotSupportedException("The planar edge does not meet the seam of a curved face.");
        return (hit.Face, FindSheetCornerEdge(hit.Face, hit.Seam, hit.Corner, allowance));

        bool TouchesPicked(Point3d corner) => Math.Min(corner.OffsetFrom(ends.Start).Length, corner.OffsetFrom(ends.End).Length) <= allowance;
    }

    private BrepEdgeId FindSheetCornerEdge(BrepFaceId face, BrepEdgeId seam, Point3d corner, double allowance)
    {
        BrepEdgeId? border = null;
        foreach (var edge in ReadAllSheetEdges(GetFace(face)))
        {
            if (edge == seam)
                continue;
            var (a, b) = ReadSheetEdgeEnds(edge);
            if (Math.Min(a.OffsetFrom(corner).Length, b.OffsetFrom(corner).Length) > allowance)
                continue;
            if (border.HasValue)
                throw new NotSupportedException("The continuation is ambiguous at the shared corner.");
            border = edge;
        }
        return border ?? throw new NotSupportedException("The adjacent face has no boundary edge at the seam corner.");
    }

    private BrepSheetSideExtension SewContinuedSheetSide(List<SheetSideContinuationPart> parts, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var stitched = BrepStitcher.StitchAdvanced(parts.Select(part => part.Body).ToArray(), Tolerance,
            new(SplitEdgesAtVertices: false)).Body;
        if (stitched._faces.Length != parts.Count || !stitched.IsSheet || stitched.CheckTopology(cancellationToken).Length != 0)
            throw new NotSupportedException("The continued faces did not sew into one valid sheet.");

        var faces = ImmutableArray.CreateBuilder<BrepSheetFaceContinuation>(parts.Count);
        var edges = new BrepEdgeId?[_edges.Length];
        for (var i = 0; i < parts.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var part = parts[i];
            var before = part.Body.GetFace(new(0));
            var after = stitched.GetFace(new(i));
            var localToStitched = new Dictionary<BrepEdgeId, BrepEdgeId>();
            for (var l = 0; l < before.Loops.Length; l++)
            {
                var oldLoop = part.Body.GetLoop(before.Loops[l]);
                var newLoop = stitched.GetLoop(after.Loops[l]);
                for (var t = 0; t < oldLoop.TrimCount; t++)
                    if (oldLoop.GetTrim(t).Edge is { } a && newLoop.GetTrim(t).Edge is { } b)
                        localToStitched.TryAdd(a, b);
            }
            foreach (var (old, local) in part.Edges)
                if (localToStitched.TryGetValue(local, out var current))
                {
                    if (edges[old.Index] is { } prior && prior != current)
                        throw new NotSupportedException("The two continuations of a seam did not join to the same edge.");
                    edges[old.Index] = current;
                }
            faces.Add(new(part.Source, new(i)));
        }

        var attributes = (BrepEdge[])stitched._edges.Clone();
        var edgeMap = ImmutableArray.CreateBuilder<BrepSheetSideEdgeContinuation>(edges.Length);
        for (var i = 0; i < edges.Length; i++)
        {
            if (edges[i] is { } mapped)
                attributes[mapped.Index] = attributes[mapped.Index] with { MassAttribute = _edges[i].MassAttribute };
            edgeMap.Add(new(new(i), edges[i]));
        }
        var result = new Brep(stitched._vertices, attributes, stitched._loops, stitched._faces, stitched._shells, stitched._regions, Tolerance);
        return new(CertifiedSurfaceExtensionStatus.Extended, result, faces.MoveToImmutable(), edgeMap.MoveToImmutable());
    }

    private BrepEdgeId[] ReadAllSheetEdges(BrepFace face) => face.Loops.ToArray()
        .SelectMany(loop => GetLoop(loop).Edges.ToArray()).Select(use => use.Edge).Distinct().ToArray();

    private List<BrepFaceId> ReadIncidentSheetFaces(BrepEdgeId edge)
    {
        var faces = new List<BrepFaceId>(2);
        foreach (var use in GetRadialEdgeUses(edge))
            if (!faces.Contains(use.Face))
                faces.Add(use.Face);
        return faces;
    }

    private (Point3d Start, Point3d End) ReadSheetEdgeEnds(BrepEdgeId id)
    {
        var edge = GetEdge(id);
        if (edge.StartVertex is not { } start || edge.EndVertex is not { } end)
            throw new NotSupportedException("A continuation edge must have two vertex references.");
        return (GetVertex(start).Point, GetVertex(end).Point);
    }

    private static Point3d SheetContinuationCorner(BSplineSurface surface, Bounds2d domain,
        SurfaceBoundarySides side, SurfaceBoundarySides across) => side is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MaximumU
        ? surface.Evaluate(SheetSideCoordinate(domain, side), SheetSideCoordinate(domain, across))
        : surface.Evaluate(SheetSideCoordinate(domain, across), SheetSideCoordinate(domain, side));

    private readonly record struct SheetPlanarNeighbor(SurfaceBoundarySides Side, BrepFaceId Face, BrepEdgeId Edge, BrepEdgeId Seam);

    private sealed record SheetSideContinuationPart(BrepFaceId Source, Brep Body, Dictionary<BrepEdgeId, BrepEdgeId> Edges);
}
