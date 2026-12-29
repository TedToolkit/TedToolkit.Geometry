// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts doc/src/project.rs::closed_by_silhouettes, without_interior_lines and names_after_drops.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    /// <summary>Projects one curved face whose boundary and closing silhouettes read as lines, arcs and circles.</summary>
    /// <param name="body">The current geometry of the projected body.</param>
    /// <param name="face">The selected face in this snapshot.</param>
    /// <param name="frame">The sketch plane. The view direction is its Z axis.</param>
    /// <param name="projection">A closed projection with shared fixed points and analytic curves, or empty on refusal.</param>
    /// <param name="sourceEdges">One source edge per retained piece in sketch order (segments, circles, arcs).
    /// Empty after silhouette insertion, since a reordered piece cannot inherit the old edge's name.</param>
    /// <param name="cancellationToken">Cancels edge reading, silhouette clipping or boundary checks.</param>
    /// <returns>True for a closed unambiguous outline with up to 512 curves and 512 points.</returns>
    /// <remarks>Supply the current face ID after an edit. Use this projection with
    /// <see cref="TryRebindProjectedFace"/> to transfer linked identities, then solve the returned request.
    /// A cylindrical rim seen edge-on contributes its full projected extent, including any turning point
    /// inside the arc. Hidden seams, point images and crossbars through the outline contribute no segments.
    /// A circle has no open ends. A face bounded by seams alone uses all certified silhouettes.
    /// Unsupported curves and ambiguous or incomplete loops cause refusal.</remarks>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face index is invalid.</exception>
    /// <exception cref="ArgumentException">The sketch plane is invalid.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public static bool TryProjectCurvedFace(Brep body, BrepFaceId face, Frame3d frame, out SketchSolveRequest2d projection,
        out ImmutableArray<BrepEdgeId> sourceEdges, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        cancellationToken.ThrowIfCancellationRequested();
        if ((uint)face.Index >= (uint)body.Faces.Length)
            throw new ArgumentOutOfRangeException(nameof(face));
        if (!double.IsFinite(frame.Origin.X) || !double.IsFinite(frame.Origin.Y) || !double.IsFinite(frame.Origin.Z) ||
            !frame.IsValid())
            throw new ArgumentException("Supply a finite orthonormal sketch plane.", nameof(frame));

        projection = default;
        sourceEdges = [];
        if (body.GetFace(face).Surface.IsPlanar())
            return false;

        // Outline connectivity uses the body's vertex diagonal, while the
        // projected pieces use the planar edge reader's own tolerance.
        var bounds = Bounds3d.Empty;
        foreach (var vertex in body.Vertices)
        {
            cancellationToken.ThrowIfCancellationRequested();
            bounds = bounds.Include(vertex.Point);
        }
        var diagonal = bounds.Size.Length;
        var size = double.IsFinite(diagonal) && diagonal > 0 ? Math.Max(diagonal, 1e-9) : 1;
        var tolerance = size * 1e-6;
        var edgeTolerance = body.GetPlanarEdgesTolerance(cancellationToken);
        var edges = body.GetFaceEdgeIds(face).Where(edge => !body.IsFaceOnBothSidesOfEdge(face, edge)).ToArray();
        if (edges.Length > MaximumFaceBoundarySize)
            return false;
        var outline = new List<PlanarCurvePiece>();
        var owners = new List<BrepEdgeId>();
        foreach (var edge in edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var entity = body.GetEdge(edge);
            if (ProjectFaceLine(entity, frame) is { } span)
            {
                if (span.Start.DistanceTo(span.End) > edgeTolerance)
                {
                    owners.Add(edge);
                    outline.Add(new PlanarCurvePiece.Segment(new ProfileLine(span.Start, span.End)));
                }
                continue;
            }

            // project.rs::projected_edges_owned keeps the edge address on every
            // exact piece. Read the complete interval before simplifying a conic.
            if (body.ReadPlanarEdges([edge], frame, cancellationToken).Pieces[0] is not { } image)
                return false;
            foreach (var piece in PlanarOutline.TidyStretch([image]))
            {
                if (piece is not (PlanarCurvePiece.Segment { Geometry: ProfileLine } or PlanarCurvePiece.Arc or PlanarCurvePiece.Circle))
                    return false;
                owners.Add(edge);
                outline.Add(piece);
            }
            if (outline.Count > MaximumFaceBoundarySize)
                return false;
        }

        var ends = new List<Point2d>(2 * outline.Count);
        foreach (var piece in outline)
        {
            if (ReadOpenEnds(piece) is not { } pair)
                continue;
            ends.Add(pair.Start);
            ends.Add(pair.End);
        }
        var open = ends.Where(point => ends.Count(other => point.DistanceTo(other) <= tolerance) == 1).ToArray();
        if (open.Length > 0 || outline.Count == 0)
        {
            var traces = body.ProjectFaceSilhouettes(frame, cancellationToken);
            if (traces.UnsupportedFaces.Contains(face))
                return false;
            foreach (var trace in traces.Curves)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (trace.Face != face)
                    continue;
                var pieces = PlanarOutline.TidySilhouette([trace.Geometry]);
                if (pieces.IsEmpty)
                    continue;
                if (ends.Count == 0 ||
                    ReadOpenEnds(pieces[0]) is { } first && ReadOpenEnds(pieces[^1]) is { } last &&
                    Closes(first.Start) && Closes(last.End))
                    outline.AddRange(pieces);
            }

            // The new pieces have no corresponding old edge. Merging can also
            // change order, even if adding and dropping leave the count intact.
            if (outline.Count != owners.Count)
            {
                owners.Clear();
                var snapped = PlanarOutline.SnapSharedEndpoints([.. outline], tolerance);
                outline = [.. PlanarOutline.MergeCoincident(snapped.AsSpan(), Math.Max(1e-7, size * 1e-9))];
            }
        }
        if (outline.Count is 0 or > MaximumFaceBoundarySize)
            return false;

        // Evaluate the complete host set before removing any segment. Retain
        // correspondence by original piece index only on the edge-only path.
        var remove = PlanarOutline.GetInteriorLineIndices([.. outline], tolerance);
        var vertices = new List<SketchPoint2d>();
        var segments = new List<SketchSegment2d>();
        var circles = new List<SketchCircle2d>();
        var arcs = new List<SketchArc2d>();
        var sources = ImmutableArray.CreateBuilder<BrepEdgeId>();
        var circleSources = new List<BrepEdgeId>();
        var arcSources = new List<BrepEdgeId>();
        for (var i = 0; i < outline.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (remove.Contains(i))
                continue;
            switch (outline[i])
            {
                case PlanarCurvePiece.Segment { Geometry: ProfileLine line }:
                    var start = Address(line.Start);
                    var end = Address(line.End);
                    if (start == end)
                        return false;
                    segments.Add(new(start, end));
                    if (owners.Count != 0)
                        sources.Add(owners[i]);
                    break;
                case PlanarCurvePiece.Circle circle:
                    circles.Add(new(Address(circle.Center), circle.Radius, IsFixed: true));
                    if (owners.Count != 0)
                        circleSources.Add(owners[i]);
                    break;
                case PlanarCurvePiece.Arc arc:
                    arcs.Add(new(Address(arc.Center), Address(arc.Start), Address(arc.End), IsFixed: true));
                    if (owners.Count != 0)
                        arcSources.Add(owners[i]);
                    break;
                default:
                    return false;
            }
        }
        if (vertices.Count > MaximumFaceBoundarySize)
            return false;

        var points = vertices.ToArray();
        var sketch = new SketchSolveRequest2d(points)
        {
            Segments = segments.ToArray(),
            Circles = circles.ToArray(),
            Arcs = arcs.ToArray(),
        };
        var curves = DescribeLinkCurves(sketch, cancellationToken).ToArray();
        var owned = Enumerable.Range(0, points.Length).ToArray();
        if (!IsAnalyticFaceCandidate(curves, points, owned) || ReadFaceBoundaries(curves, points, owned, cancellationToken) is null)
            return false;
        projection = sketch;
        // DescribeLinkCurves reads the three request arrays in this order.
        sources.AddRange(circleSources);
        sources.AddRange(arcSources);
        sourceEdges = sources.ToImmutable();
        return true;

        bool Closes(Point2d point) => open.Any(endpoint => endpoint.DistanceTo(point) <= tolerance);

        int Address(Point2d point)
        {
            for (var i = 0; i < vertices.Count; i++)
                if (vertices[i].Position.DistanceTo(point) <= FaceBoundaryTolerance)
                    return i;
            vertices.Add(new(point, true));
            return vertices.Count - 1;
        }
    }

    private static (Point2d Start, Point2d End)? ReadOpenEnds(PlanarCurvePiece piece) => piece switch
    {
        PlanarCurvePiece.Segment { Geometry: ProfileLine line } => (line.Start, line.End),
        PlanarCurvePiece.Arc arc => (arc.Start, arc.End),
        _ => null,
    };

    private static PlanarLinearExtent? ProjectFaceLine(BrepEdge edge, Frame3d frame)
    {
        // The projected ends of an arc can be strictly inside its image.
        // Read the complete trimmed spline before testing for a line.
        if (edge.Curve is BSplineCurve spline)
            return spline.Extract(edge.Interval).ProjectOntoPlane(frame).LinearExtent;
        if (edge.Curve is LineSegment3d or Line3d)
            return new(frame.DropToPlane(edge.Curve.Evaluate(edge.Interval.Min)), frame.DropToPlane(edge.Curve.Evaluate(edge.Interval.Max)));
        return null;
    }
}
