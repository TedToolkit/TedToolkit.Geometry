// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the fixed-interface case of deform/brep.rs::{deform_brep,check_boundary_edge_fixed}.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    [Flags]
    private enum MorphOwnership : byte
    {
        None,
        Selected,
        Kept,
        Shared = Selected | Kept,
    }

    internal bool TryMorphSelectedSheet(SurfaceMorphMap map, HashSet<BrepFaceId> selected, double tolerance,
        [NotNullWhen(true)] out Brep? body, CancellationToken cancellationToken)
    {
        body = null;
        if (_regions is not [{ IsExterior: true }] || _shells is not [{ Vertex: null } shell] || !shell.WireEdges.IsEmpty ||
            CheckTopology(cancellationToken).Length != 0)
            return false;

        try
        {
            var edgeOwners = new MorphOwnership[_edges.Length];
            var vertexOwners = new MorphOwnership[_vertices.Length];
            if (!TryReadMorphSheetOwnership(selected, edgeOwners, vertexOwners, out var bounds, cancellationToken) ||
                !map.TryGetAffineTransform(bounds, out var transform) ||
                !FloatingPointExpansion.TryDeterminant(transform.XAxis, transform.YAxis, transform.ZAxis, out var determinant) ||
                FloatingPointExpansion.Sign(determinant) <= 0)
                return false;

            var vertices = (BrepVertex[])_vertices.Clone();
            for (var i = 0; i < vertices.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var point = vertices[i].Point;
                if (vertexOwners[i] == MorphOwnership.Shared && !ProvesMorphFixedPoint(transform, point))
                    return false;
                if (vertexOwners[i] == MorphOwnership.Selected)
                    vertices[i] = vertices[i] with { Point = MapPoint(transform, point) };
            }

            var edges = (BrepEdge[])_edges.Clone();
            for (var i = 0; i < edges.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var edge = edges[i];
                if (edgeOwners[i] == MorphOwnership.Selected && !HasExactMorphSegmentEnds(edge, vertices))
                    edges[i] = edge with { Curve = MapCurve(edge.Curve, transform) };
            }

            var faces = (BrepFace[])_faces.Clone();
            foreach (var id in selected)
            {
                cancellationToken.ThrowIfCancellationRequested();
                faces[id.Index] = MapFace(faces[id.Index], transform, reverse: false);
                if (!IsRegularMorphPanel(faces[id.Index]))
                    return false;
            }

            var candidate = new Brep(vertices, edges, _loops, faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
            for (var i = 0; i < edges.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if ((edgeOwners[i] & MorphOwnership.Selected) == 0)
                    continue;
                var edge = edges[i];
                var limit = Math.Min(tolerance, edge.Tolerance > 0 ? edge.Tolerance : Tolerance);
                if (!HasExactMorphSegmentEnds(edge, vertices) || !(limit > 0) ||
                    !candidate.TryBoundEdgeTrimGap(new(i), limit, out _, cancellationToken))
                    return false;
            }

            if (candidate.CheckTopology(cancellationToken).Length != 0)
                return false;
            body = transform == Transform3d.Identity ? this : candidate;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private bool TryReadMorphSheetOwnership(HashSet<BrepFaceId> selected, Span<MorphOwnership> edgeOwners,
        Span<MorphOwnership> vertexOwners, out Bounds3d bounds, CancellationToken cancellationToken)
    {
        bounds = Bounds3d.Empty;
        var occurrences = new byte[_edges.Length];
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = _faces[i];
            if (!IsRegularMorphPanel(face))
                return false;
            var id = new BrepFaceId(i);
            var owner = selected.Contains(id) ? MorphOwnership.Selected : MorphOwnership.Kept;
            if (owner == MorphOwnership.Selected)
                bounds = bounds.Union(face.Surface.GetControlNetBounds());
            foreach (var loopId in face.Loops)
            {
                var loop = GetLoop(loopId);
                if (loop.TrimCount == 0)
                    return false;
                for (var j = 0; j < loop.TrimCount; j++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (loop.GetTrim(j).Edge is not { } edge)
                        return false;
                    // Count natural face occurrences. Opposite uses of the same sheet face
                    // do not add radial neighbors.
                    if (++occurrences[edge.Index] > 2)
                        return false;
                    edgeOwners[edge.Index] |= owner;
                }
            }
        }

        var hasInterface = false;
        var hasBoundary = false;
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = _edges[i];
            var owner = edgeOwners[i];
            if (owner == MorphOwnership.None || edge.StartVertex is not { } start || edge.EndVertex is not { } end)
                return false;
            if ((owner & MorphOwnership.Selected) != 0)
            {
                if (!HasExactMorphSegmentEnds(edge, _vertices))
                    return false;
                // The exact segment proof identifies these stored vertices with the spatial
                // edge endpoints, so including them encloses both even outside the face net.
                bounds = bounds.Include(_vertices[start.Index].Point).Include(_vertices[end.Index].Point);
            }
            vertexOwners[start.Index] |= owner;
            vertexOwners[end.Index] |= owner;
            hasInterface |= owner == MorphOwnership.Shared;
            hasBoundary |= occurrences[i] == 1;
        }
        return hasInterface && hasBoundary;
    }

    private static bool HasExactMorphSegmentEnds(BrepEdge edge, ReadOnlySpan<BrepVertex> vertices)
    {
        if (edge.CurveLabel is not null || edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
            edge.Interval.Min != edge.Curve.DomainStart || edge.Interval.Max != edge.Curve.DomainEnd)
            return false;
        var a = vertices[start.Index].Point;
        var b = vertices[end.Index].Point;
        return a != b && (edge.Curve switch
        {
            LineSegment3d line => line.Start == a && line.End == b,
            BSplineCurve { Degree: 1, IsClamped: true, ControlPoints: [var first, var last] } => first == a && last == b,
            _ => false,
        });
    }

    private static bool IsRegularMorphPanel(BrepFace face)
    {
        if (face.SurfaceLabel is not null || face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
            face.DraftedSurface is not null || face.ScrewSweepDefinition is not null ||
            face.Surface is not { DegreeU: 1, DegreeV: 1, Weights.IsEmpty: true, ControlPoints: [var a, var b, var c, var d] })
            return false;

        var origin = new RoundedVector3d(a);
        var u = new RoundedVector3d(c) - origin;
        var v = new RoundedVector3d(b) - origin;
        return SameDiagonal(a.X, b.X, c.X, d.X) && SameDiagonal(a.Y, b.Y, c.Y, d.Y) &&
            SameDiagonal(a.Z, b.Z, c.Z, d.Z) && u.Cross(v).ScaledLength().Low > 0;

        static bool SameDiagonal(double a, double b, double c, double d) =>
            FloatingPointExpansion.IsZero(FloatingPointExpansion.Subtract(
                FloatingPointExpansion.Add([a], [d]), FloatingPointExpansion.Add([b], [c])));
    }

    private static bool ProvesMorphFixedPoint(Transform3d transform, Point3d point)
    {
        // Fixed endpoints fix the entire straight interface under an affine map. Compare
        // the exact coefficient evaluation as well as the coordinates used to build the result.
        var coordinates = point.OffsetFrom(default);
        var (x, y, z) = (transform.XAxis, transform.YAxis, transform.ZAxis);
        return transform.Transform(point) == point &&
            IsFixed(new(x.X, y.X, z.X), transform.Origin.X, point.X) &&
            IsFixed(new(x.Y, y.Y, z.Y), transform.Origin.Y, point.Y) &&
            IsFixed(new(x.Z, y.Z, z.Z), transform.Origin.Z, point.Z);

        bool IsFixed(Vector3d coefficients, double origin, double expected) =>
            FloatingPointExpansion.TryDot(coefficients, coordinates, out var linear) &&
            FloatingPointExpansion.IsZero(FloatingPointExpansion.Subtract(FloatingPointExpansion.Add(linear, [origin]), [expected]));
    }
}
