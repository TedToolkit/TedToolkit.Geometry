// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts SolidCore's topology/face/p1.rs and topology/trimming_tools.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Adds the natural U and V seams to a full doubly periodic face with no edge loops.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="body">The snapshot with explicit seams on success, or this snapshot otherwise.</param>
    /// <param name="cancellationToken">Cancels the operation before publishing the replacement snapshot.</param>
    /// <returns>True when both missing seam edges were inserted into the original face.</returns>
    /// <remarks>The face and its point loops retain their IDs. A point loop must have a unique surface
    /// location away from both seams. Each new edge is used twice, on opposite sides of the UV rectangle.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is outside this snapshot.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    /// <exception cref="ArithmeticException">The surface or a point location cannot be resolved in double precision.</exception>
    public bool TryAddDoublyPeriodicFaceSeams(BrepFaceId face, out Brep body, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var source = RequireFaceForQuery(face);
        var surface = source.Surface;
        body = this;
        foreach (var loop in source.Loops)
        {
            if (GetLoop(loop).Vertex is null)
                return false;
        }

        if (!surface.IsPeriodic(SurfaceParameterAxis.U) || !surface.IsPeriodic(SurfaceParameterAxis.V) ||
            !surface.IsClosed(SurfaceParameterAxis.U, distanceTolerance: Tolerance) ||
            !surface.IsClosed(SurfaceParameterAxis.V, distanceTolerance: Tolerance) ||
            surface.FindSingularities(Tolerance) != SurfaceBoundarySides.None)
            return false;

        foreach (var id in source.Loops)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var vertex = GetVertex(GetLoop(id).Vertex!.Value);
            var tolerance = Math.Max(Tolerance, vertex.Tolerance);
            if (!surface.TryDropPoint(vertex.Point, out var drop, mode: SurfacePointDropMode.OnSurface,
                    distanceTolerance: tolerance) ||
                drop.HasMultipleSolutions || surface.FindSeam(drop.Parameters, tolerance).Directions != SurfaceSeamDirections.None)
                return false;
        }

        var corner = new BrepVertexId(_vertices.Length);
        var alongU = new BrepEdgeId(_edges.Length);
        var alongV = new BrepEdgeId(_edges.Length + 1);
        var outer = new BrepLoopId(_loops.Length);
        var uCurve = surface.CreateIsoCurveAtV(surface.DomainV.Start);
        var vCurve = surface.CreateIsoCurveAtU(surface.DomainU.Start);
        BrepVertex[] vertices = [.. _vertices, new(surface.Evaluate(surface.DomainU.Start, surface.DomainV.Start))];
        BrepEdge[] edges = [.. _edges, new(uCurve, new(uCurve.DomainStart, uCurve.DomainEnd), corner, corner),
            new(vCurve, new(vCurve.DomainStart, vCurve.DomainEnd), corner, corner)];
        BrepLoop[] loops = [.. _loops, new(CreateDoublyPeriodicSeamUses(surface, alongU, alongV))];
        var faces = (BrepFace[])_faces.Clone();
        faces[face.Index] = source.WithLoops([outer, .. source.Loops]);

        BrepEdgeUseReference[]?[]? radial = null;
        if (_authoredRadialUses is not null)
        {
            // All preexisting face loops are point loops, so no authored edge occurrence shifts.
            radial = new BrepEdgeUseReference[]?[edges.Length];
            _authoredRadialUses.CopyTo(radial, 0);
        }

        cancellationToken.ThrowIfCancellationRequested();
        body = new(vertices, edges, loops, faces, _shells, _regions, radial, tolerance: Tolerance);
        return true;
    }

    internal static BrepEdgeUse[] CreateDoublyPeriodicSeamUses(BSplineSurface surface, BrepEdgeId alongU, BrepEdgeId alongV)
    {
        var (u0, u1) = surface.DomainU;
        var (v0, v1) = surface.DomainV;
        Point3d lowerLeft = new(u0, v0, 0), lowerRight = new(u1, v0, 0);
        Point3d upperLeft = new(u0, v1, 0), upperRight = new(u1, v1, 0);
        return
        [
            new(alongU, false, new LineSegment3d(lowerLeft, lowerRight)),
            new(alongV, false, new LineSegment3d(lowerRight, upperRight)),
            new(alongU, true, new LineSegment3d(upperLeft, upperRight)),
            new(alongV, true, new LineSegment3d(lowerLeft, upperLeft))
        ];
    }
}
