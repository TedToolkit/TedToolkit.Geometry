// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the followed circular foot round in SolidCore's offset/offset_faces.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? MoveWithRingRound(ReadOnlySpan<BrepFaceId> selection, double distance, double tolerance,
        CancellationToken cancellationToken, SupportOffsetLineage? lineage)
    {
        if (selection.Length != 1)
            return null;
        var wallId = selection[0];
        var wall = GetFace(wallId);
        if (wall.Surface.RecognizeAnalyticSupport(0) is not CylinderSurface3d)
            return null;
        var neighbors = new HashSet<BrepFaceId>();
        foreach (var loop in wall.Loops)
            foreach (var trim in GetLoop(loop).Edges)
                foreach (var use in GetRadialEdgeUses(trim.Edge))
                    if (use.Face != wallId)
                        neighbors.Add(use.Face);
        var ringNeighbors = neighbors.Select(id => (Face: id, Support: ReadRoundTorus(GetFace(id))))
            .Where(side => side.Support is not null).ToArray();
        if (ringNeighbors.Length != 1)
            return null;

        cancellationToken.ThrowIfCancellationRequested();
        if (!ExactRoundBuilder.TryRemoveRound(this, ringNeighbors[0].Face, out var sharpened, out var joint, tolerance))
            throw new NotSupportedException("The neighboring toroidal round could not be removed exactly.");
        Brep? moved = null;
        foreach (var side in sharpened.GetRadialEdgeUses(joint))
        {
            var face = sharpened.GetFace(side.Face);
            if (face.Surface.RecognizeAnalyticSupport(0) is not CylinderSurface3d cylinder ||
                sharpened.ReadCylinderBoundary(side.Face, joint, tolerance) is not { } boundary)
                continue;
            moved = sharpened.MoveCylinderBand(side.Face, cylinder, boundary, distance, tolerance, cancellationToken);
            break;
        }
        if (moved is null)
            throw new NotSupportedException("The restored cylindrical wall needs two closed rims on planar supports.");
        cancellationToken.ThrowIfCancellationRequested();
        if (!ExactRoundBuilder.TryInsertCircularRound(moved, joint, ringNeighbors[0].Support!.MinorRadius,
            out var rounded, out var round, tolerance))
            throw new InvalidOperationException("The original circular round does not fit the displaced wall.");
        if (lineage is not null)
            ReadFollowedRingOrigins(ringNeighbors[0].Face, rounded, round, lineage, cancellationToken);
        return rounded;
    }

    private static TorusSurface3d? ReadRoundTorus(BrepFace face)
    {
        if (face.SurfaceLabel is TorusFaceLabel label && label.MajorRadius > label.MinorRadius && label.MinorRadius > 0)
        {
            var torus = new TorusSurface3d(label.Frame, label.MajorRadius, label.MinorRadius);
            if (face.Surface.LiesOnAnalyticSupport(torus))
                return torus;
        }
        return face.Surface.RecognizeAnalyticSupport(0) as TorusSurface3d;
    }

    private Dictionary<BrepEdgeId, int>? ReadCylinderBoundary(BrepFaceId wall, BrepEdgeId restored, double tolerance)
    {
        var uses = GetFace(wall).Loops.ToArray().SelectMany(loop => GetLoop(loop).Edges.ToArray())
            .GroupBy(use => use.Edge);
        var rimCount = 0;
        var edges = new Dictionary<BrepEdgeId, int>();
        foreach (var group in uses)
        {
            var edge = GetEdge(group.Key);
            var radial = GetRadialEdgeUses(group.Key);
            var count = group.Count();
            if (edge.StartVertex is null || edge.EndVertex is null || radial.Length != 2)
                return null;
            if (edge.StartVertex == edge.EndVertex)
            {
                var cap = radial[0].Face == wall ? radial[1].Face : radial[0].Face;
                if (count != 1 || cap == wall || ReadAxialCapPlane(GetFace(cap), tolerance, allowCapRoundoff: true) is null)
                    return null;
                rimCount++;
            }
            else if (count != 2 || radial[0].Face != wall || radial[1].Face != wall)
                return null;
            edges.Add(group.Key, count);
        }
        // Radial scaling preserves the wall's parameterization, including nonaffine periodic trims.
        return rimCount == 2 && edges.Count <= 3 && edges.GetValueOrDefault(restored) == 1 ? edges : null;
    }

    private Brep MoveCylinderBand(BrepFaceId wall, CylinderSurface3d cylinder, Dictionary<BrepEdgeId, int> changed,
        double distance, double tolerance,
        CancellationToken cancellationToken)
    {
        var face = GetFace(wall);
        var domain = face.Surface.ActiveSurfaceBounds;
        var u = domain.U.Evaluate(.37);
        var v = domain.V.Evaluate(.41);
        var point = face.Surface.Evaluate(u, v);
        var radial = point.OffsetFrom(cylinder.Frame.Origin);
        radial = radial.Subtract(cylinder.Frame.ZAxis.Scale(radial.Dot(cylinder.Frame.ZAxis)));
        if (!face.Surface.TryEvaluateNormal(u, v, out var natural) || !radial.TryNormalizeDirection(out var direction))
            throw new NotSupportedException("The cylindrical face has no regular radial orientation.");
        var outward = ReadOutwardFaceUse(wall).IsReversed ? natural.Scale(-1) : natural;
        var alignment = outward.Dot(direction);
        if (Math.Abs(alignment) < .99)
            throw new NotSupportedException("The wall must have a cylindrical normal.");
        var radius = cylinder.Radius + Math.CopySign(1, alignment) * distance;
        var scale = radius / cylinder.Radius;
        if (!(radius > tolerance && double.IsFinite(scale)))
            throw new InvalidOperationException("The moved cylindrical wall has collapsed.");
        if (scale == 1)
            throw new InvalidOperationException("The radial offset cannot be resolved.");
        var transform = CreateRadialScale(cylinder.Frame, scale);
        var faces = (BrepFace[])_faces.Clone();
        var edges = (BrepEdge[])_edges.Clone();
        var loops = (BrepLoop[])_loops.Clone();
        var vertices = (BrepVertex[])_vertices.Clone();
        var movedVertices = new HashSet<BrepVertexId>();
        foreach (var id in changed.Keys)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = GetEdge(id);
            edges[id.Index] = edge with
            {
                Curve = MapCurve(edge.Curve, transform),
                CurveLabel = edge.CurveLabel is { } label ? MapCurve(label, transform) : null,
            };
            MoveVertex(edge.StartVertex);
            MoveVertex(edge.EndVertex);
        }
        faces[wall.Index] = new(face.NurbsForm.Transform(transform), face.Loops.ToArray(), face.FirstSideIsReversed,
            face.MassAttribute, face.ModeledDomain, new CylinderFaceLabel(cylinder.Frame, radius));
        // The radial map fixes both cap planes. Only their trim curves have to be recharted.
        RebuildPlanarControlNeighbors(faces, edges, vertices, loops, [wall.Index], changed, movedVertices, allowAffineSupport: true);
        for (var i = 0; i < faces.Length; i++)
            if (!ReferenceEquals(faces[i], _faces[i]) && _faces[i].MassAttribute is { } attribute)
                faces[i] = faces[i].WithMassAttribute(attribute);
        return new(vertices, edges, loops, faces, _shells, _regions, tolerance);

        void MoveVertex(BrepVertexId? id)
        {
            if (id is { } vertex && movedVertices.Add(vertex))
                vertices[vertex.Index] = GetVertex(vertex) with { Point = transform.Transform(GetVertex(vertex).Point) };
        }
    }
}
