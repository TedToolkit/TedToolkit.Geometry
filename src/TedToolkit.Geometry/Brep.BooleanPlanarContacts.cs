// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the coincident material-side rule in boolean/merge/p4.rs::coincident_keep.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record BooleanPolygon(BrepFaceUse MaterialSide, Vector3d Normal, BrepEdgeUse[] Edges);

    private sealed class PlanarCoincidence(bool matchVertices)
    {
        public List<(int Source, int Target)> Faces { get; } = [];
        public HashSet<(int Source, int Target)> Edges { get; } = [];
        public HashSet<(int Source, int Target)>? Vertices { get; } = matchVertices ? [] : null;
    }

    internal ((int Source, int Target)[] Faces, (int Source, int Target)[] Edges, (int Source, int Target)[] Vertices)
        ReadCoincidentProvenancePairs(Brep other, double tolerance, CancellationToken cancellationToken, bool matchVertices)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();
        var matches = new PlanarCoincidence(matchVertices);
        if (!IsManifoldSolid || !other.IsManifoldSolid ||
            TryCombineCompletePlanarContacts(this, other, BrepBooleanOperation.Union, tolerance, cancellationToken,
                coincidence: matches) is null || matches.Faces.Count != _faces.Length ||
            matches.Edges.Count != _edges.Length || matches.Edges.Count != other._edges.Length ||
            matches.Edges.Select(pair => pair.Source).Distinct().Count() != other._edges.Length ||
            matches.Edges.Select(pair => pair.Target).Distinct().Count() != _edges.Length)
            throw new NotSupportedException("The solids do not have complete matching planar faces and edges.");
        if (matches.Vertices is { } vertices &&
            (vertices.Count != _vertices.Length || vertices.Count != other._vertices.Length ||
             vertices.Select(pair => pair.Source).Distinct().Count() != other._vertices.Length ||
             vertices.Select(pair => pair.Target).Distinct().Count() != _vertices.Length))
            throw new NotSupportedException("The solids do not have complete matching vertices.");
        return (matches.Faces.ToArray(), [..matches.Edges.OrderBy(pair => pair.Target)],
            matches.Vertices is { } matched ? [..matched.OrderBy(pair => pair.Target)] : []);
    }

    private static Brep? TryCombineCompletePlanarContacts(Brep first, Brep second, BrepBooleanOperation operation,
        double tolerance, CancellationToken cancellationToken, ShellLineage? lineage = null, PlanarCoincidence? coincidence = null,
        BrepBooleanTrace? provenance = null)
    {
        var aBounds = VertexBounds(first).Expand(tolerance);
        var bBounds = VertexBounds(second);
        if (aBounds.Min.X > bBounds.Max.X || bBounds.Min.X > aBounds.Max.X || aBounds.Min.Y > bBounds.Max.Y ||
            bBounds.Min.Y > aBounds.Max.Y || aBounds.Min.Z > bBounds.Max.Z || bBounds.Min.Z > aBounds.Max.Z)
            return null;
        if (ReadPolygons(first) is not { } left || ReadPolygons(second) is not { } right)
            return null;

        var matches = new List<(BooleanPolygon First, BooleanPolygon Second, List<BooleanEdgeMate> Mates, bool SameSide)>();
        var used = new HashSet<BrepFaceId>();
        foreach (var a in left)
        {
            cancellationToken.ThrowIfCancellationRequested();
            foreach (var b in right)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (a.Edges.Length != b.Edges.Length || a.Normal.Cross(b.Normal).Length > 1e-10 || FindMates(a, b) is not { } mates)
                    continue;
                if (!used.Add(b.MaterialSide.Face))
                    return null;
                matches.Add((a, b, mates, a.Normal.Dot(b.Normal) > 0));
                break;
            }
        }

        // Full same-sided matches bound the same set of material regions. SolidCore retains the primary boundary once.
        if (matches.Count == left.Length && left.Length == right.Length && matches.All(match => match.SameSide))
        {
            if (coincidence is not null)
                foreach (var match in matches)
                {
                    coincidence.Faces.Add((match.Second.MaterialSide.Face.Index, match.First.MaterialSide.Face.Index));
                    foreach (var edge in match.Mates)
                    {
                        coincidence.Edges.Add((edge.Second.Index, edge.First.Index));
                        if (coincidence.Vertices is not { } vertices)
                            continue;
                        var a = first.GetEdge(edge.First);
                        var b = second.GetEdge(edge.Second);
                        var (start, end) = edge.Reversed ? (b.EndVertex, b.StartVertex) : (b.StartVertex, b.EndVertex);
                        vertices.Add((start!.Value.Index, a.StartVertex!.Value.Index));
                        vertices.Add((end!.Value.Index, a.EndVertex!.Value.Index));
                    }
                }
            return operation == BrepBooleanOperation.Difference ? CreateEmptyBody(tolerance) : first;
        }
        if (coincidence is not null)
            return null;

        if (matches.Count == 1 && !matches[0].SameSide)
        {
            var (firstFace, secondFace, interfaceMates, _) = matches[0];
            var anchor = Anchor(first, firstFace);
            if (OnMaterialSide(first, firstFace, anchor) && OnMaterialSide(second, secondFace, anchor))
                return operation switch
                {
                    BrepBooleanOperation.Intersection => CreateEmptyBody(tolerance),
                    BrepBooleanOperation.Difference => first,
                    _ => AssembleBooleanBoundary(first, second, ExteriorWithout(left, firstFace), ExteriorWithout(right, secondFace),
                        interfaceMates, tolerance, cancellationToken, planarCuts: [], lineage: lineage, provenance: provenance,
                        guardUnionMaterial: true),
                };
        }

        // Opposed faces on a separating plane can overlap after one or both polygons split.
        foreach (var a in left)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var anchor = Anchor(first, a);
            if (!OnMaterialSide(first, a, anchor))
                continue;
            foreach (var b in right)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (a.Normal.Dot(b.Normal) >= 0 || a.Normal.Cross(b.Normal).Length > 1e-12 || !OnMaterialSide(second, b, anchor))
                    continue;
                return CombinePartialPlanarContact(first, a.MaterialSide.Face, second, b.MaterialSide.Face, operation,
                    tolerance, cancellationToken, lineage, provenance);
            }
        }
        return null;

        BooleanPolygon[]? ReadPolygons(Brep body)
        {
            var materialSides = ReadMaterialSides(body);
            var polygons = new BooleanPolygon[materialSides.Length];
            for (var i = 0; i < polygons.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var face = body._faces[i];
                if (materialSides[i] is not { } side || face.Loops.Length != 1 || face.ProceduralBlend is not null ||
                    face.ProceduralSweep is not null ||
                    (face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.Surface, relativeTolerance: 0)) is not { } plane ||
                    !plane.AxisU.TryNormalizeDirection(out var u) || !plane.AxisV.TryNormalizeDirection(out var v) ||
                    !u.Cross(v).TryNormalizeDirection(out var normal))
                    return null;
                var loop = body.GetLoop(face.Loops[0]);
                if (loop.TrimCount < 3 || loop.TrimCount != loop.Edges.Length)
                    return null;
                foreach (var use in loop.Edges)
                {
                    var edge = body.GetEdge(use.Edge);
                    if (!IsAffineBooleanEdge(edge.Curve) || !IsAffineBooleanEdge(use.ParameterCurve) || !(edge.Interval.Length > 0) ||
                        edge.StartVertex is not { } start || edge.EndVertex is not { } end || start == end)
                        return null;
                }
                polygons[i] = new(side, side.IsReversed ? normal.Scale(-1) : normal, loop.Edges.ToArray());
            }
            return polygons;
        }

        List<BooleanEdgeMate>? FindMates(BooleanPolygon a, BooleanPolygon b)
        {
            var mates = new List<BooleanEdgeMate>(a.Edges.Length);
            var remaining = b.Edges.Select(use => use.Edge).ToHashSet();
            foreach (var use in a.Edges)
            {
                var edge = first.GetEdge(use.Edge);
                var start = first.GetVertex(edge.StartVertex!.Value).Point;
                var end = first.GetVertex(edge.EndVertex!.Value).Point;
                if (start == end)
                    return null;
                BooleanEdgeMate? mate = null;
                foreach (var id in remaining)
                {
                    var other = second.GetEdge(id);
                    var otherStart = second.GetVertex(other.StartVertex!.Value).Point;
                    var otherEnd = second.GetVertex(other.EndVertex!.Value).Point;
                    var reversed = start == otherEnd && end == otherStart;
                    if (!reversed && (start != otherStart || end != otherEnd))
                        continue;
                    if (mate.HasValue)
                        return null;
                    var startGap = edge.Curve.Evaluate(edge.Interval.Min)
                        .OffsetFrom(other.Curve.Evaluate(reversed ? other.Interval.Max : other.Interval.Min)).Length;
                    var endGap = edge.Curve.Evaluate(edge.Interval.Max)
                        .OffsetFrom(other.Curve.Evaluate(reversed ? other.Interval.Min : other.Interval.Max)).Length;
                    var gap = Math.Max(startGap, endGap);
                    if (!(gap <= tolerance))
                        return null;
                    mate = new(use.Edge, id, reversed, gap, HasIndependentParameterization: true);
                }
                if (mate is not { } matched)
                    return null;
                mates.Add(matched);
                remaining.Remove(matched.Second);
            }
            return remaining.Count == 0 ? mates : null;
        }

        bool OnMaterialSide(Brep body, BooleanPolygon face, Point3d anchor)
        {
            var boundary = new HashSet<BrepVertexId>();
            foreach (var use in face.Edges)
            {
                var edge = body.GetEdge(use.Edge);
                boundary.Add(edge.StartVertex!.Value);
                boundary.Add(edge.EndVertex!.Value);
            }
            for (var i = 0; i < body._vertices.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var height = body._vertices[i].Point.OffsetFrom(anchor).Dot(face.Normal);
                if (boundary.Contains(new(i)) ? !(Math.Abs(height) <= tolerance) : !(height > tolerance))
                    return false;
            }
            var interfaceEdges = face.Edges.Select(use => use.Edge).ToHashSet();
            for (var i = 0; i < body._edges.Length; i++)
            {
                var edge = body._edges[i];
                if (edge.StartVertex is { } start && edge.EndVertex is { } end && boundary.Contains(start) &&
                    boundary.Contains(end) && !interfaceEdges.Contains(new(i)))
                    return false;
            }
            return true;
        }

        static BrepFaceUse[] ExteriorWithout(BooleanPolygon[] polygons, BooleanPolygon omitted) => polygons
            .Where(polygon => polygon.MaterialSide.Face != omitted.MaterialSide.Face)
            .Select(polygon => polygon.MaterialSide with { IsReversed = !polygon.MaterialSide.IsReversed }).ToArray();

        static Point3d Anchor(Brep body, BooleanPolygon face) => body.GetVertex(body.GetEdge(face.Edges[0].Edge).StartVertex!.Value).Point;

        static Bounds3d VertexBounds(Brep body)
        {
            var bounds = Bounds3d.Empty;
            foreach (var vertex in body._vertices)
                bounds = bounds.Include(vertex.Point);
            return bounds;
        }
    }

    private static bool IsAffineBooleanEdge(ICurve3d curve) => curve is Line3d or LineSegment3d ||
        curve is BSplineCurve { Degree: 1 } spline && spline.ControlPoints.Length == 2 &&
        (spline.Weights.IsEmpty || spline.Weights[0] == spline.Weights[1]);
}
