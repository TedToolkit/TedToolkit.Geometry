// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the retained through-bore and opening refusal of solidcore-offset/src/offset/offset_faces.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static InvalidOperationException DraftRimBoreOpening() =>
        new("The drafted cylinder supports could not be extended to close the opening.");

    private bool DraftRimHasBoreBreakout(BrepFaceId flat, PlanarSurface3d plane, Plane3d cut,
        List<(BrepFaceId Face, CylinderFaceLabel Wall)> walls, double tolerance)
    {
        var flatEdges = GetFaceEdgeIds(flat).ToHashSet();
        foreach (var (face, candidate) in walls)
        {
            if (!GetFaceEdgeIds(face).Any(flatEdges.Contains) ||
                Math.Abs(candidate.Frame.Origin.OffsetFrom(plane.Origin).Dot(plane.Normal)) >= candidate.Radius - tolerance)
                continue;
            var axis = candidate.Frame.ZAxis;
            var caps = GetFaceEdgeIds(face).SelectMany(id => GetRadialEdgeUses(id).ToArray())
                .Select(use => use.Face).Distinct().Where(id => ReadJoinPlane(GetFace(id)) is { } cap &&
                    cap.Normal.Cross(axis).Length * candidate.Radius <= tolerance).ToArray();
            if (caps.Length != 2 || Math.Abs(plane.Normal.Dot(axis)) * candidate.Radius > tolerance ||
                caps.Count(cap => GetFaceEdgeIds(cap).Any(edge => flatEdges.Contains(edge) &&
                    DraftRimChordOnPlane(edge, cut, tolerance))) != 1)
                continue;
            if (walls.Any(wall => wall.Wall.Frame.ZAxis.Cross(axis).Length * wall.Wall.Radius <= tolerance &&
                candidate.Frame.Origin.OffsetFrom(wall.Wall.Frame.Origin).Cross(axis).Length +
                    candidate.Radius < wall.Wall.Radius - tolerance))
                return true;
        }
        return false;
    }

    private Brep? AttachDraftRimBore(Brep stock, BrepFaceId bore, BrepFaceId oldNeutral, BrepFaceId newNeutral,
        BrepFaceId oldAway, BrepFaceId newAway, bool?[] sourceSides, int[][] edgeSources, CancellationToken cancellationToken)
    {
        var vertices = stock._vertices.ToList();
        var edges = stock._edges.ToList();
        var loops = stock._loops.ToList();
        var faces = stock._faces.ToList();
        var vertexIds = new Dictionary<BrepVertexId, BrepVertexId>();
        var edgeIds = new Dictionary<BrepEdgeId, BrepEdgeId>();
        var sourceBore = GetFace(bore);
        if (sourceBore.Loops is not [var sourceBoreLoop] || sourceSides[bore.Index] is not { } boreSide)
            return null;
        var boreTrims = GetLoop(sourceBoreLoop);
        if (boreTrims.TrimCount != boreTrims.Edges.Length)
            return null;
        foreach (var id in GetFaceEdgeIds(bore))
        {
            var edge = GetEdge(id);
            var output = new BrepEdgeId(edges.Count);
            edgeIds.Add(id, output);
            edgeSources[output.Index] = [id.Index];
            edges.Add(edge with { StartVertex = MapVertex(edge.StartVertex), EndVertex = MapVertex(edge.EndVertex), HeldEdgeOrder = null });
        }

        var stockSides = stock.ReadOutwardSides();
        if (!AttachCapHole(oldNeutral, newNeutral) || !AttachCapHole(oldAway, newAway) ||
            stockSides[newNeutral.Index] is not { } neutralSide)
            return null;
        var attachedBore = new BrepFaceId(faces.Count);
        faces.Add(sourceBore.WithLoops([new(loops.Count)]));
        loops.Add(new(boreTrims.Edges.ToArray().Select(use => use with { Edge = edgeIds[use.Edge] }).ToArray()));
        var shells = stock._shells.Select(shell =>
        {
            var uses = shell.Faces.ToArray();
            var match = Array.FindIndex(uses, use => use.Face == newNeutral);
            if (match < 0)
                return shell;
            var side = uses[match].IsReversed ^ neutralSide ^ boreSide;
            return new BrepShell(shell.Region, [.. uses, new(attachedBore, side)], shell.WireEdges.ToArray(), shell.Vertex);
        }).ToArray();
        var result = new Brep(vertices.ToArray(), edges.ToArray(), loops.ToArray(), faces.ToArray(), shells, stock._regions, stock.Tolerance);
        return result.IsManifoldSolid && result.CheckTopology(cancellationToken).Length == 0 &&
            edgeIds.Values.All(edge => result.ProveCylindricalBoreEdge(edge, cancellationToken)) ? result : null;

        bool AttachCapHole(BrepFaceId original, BrepFaceId rebuilt)
        {
            if (GetFace(original).Loops is not [_, var sourceHole] ||
                ReadJoinPlane(faces[rebuilt.Index]) is not { } plane ||
                stockSides[rebuilt.Index] is not { } rebuiltSide || sourceSides[original.Index] is not { } oldSide ||
                GetLoop(sourceHole).Edges is not [var use] || !edgeIds.TryGetValue(use.Edge, out var edge))
                return false;
            var spline = BrepCurveGeometry.ToBoundedSpline(GetEdge(use.Edge), 0);
            var controls = Array.ConvertAll(spline.ControlPoints.ToArray(), point =>
            {
                var uv = plane.GetParameters(point);
                return new Point3d(uv.X, uv.Y, 0);
            });
            var trim = BSplineCurve.FromControlNet(spline.Degree, controls, spline.Knots, spline.Weights);
            var loop = new BrepLoopId(loops.Count);
            loops.Add(new([new BrepEdgeUse(edge, use.IsReversed ^ oldSide ^ rebuiltSide, trim)]));
            var current = faces[rebuilt.Index];
            faces[rebuilt.Index] = current.WithLoops([.. current.Loops, loop]);
            return true;
        }

        BrepVertexId? MapVertex(BrepVertexId? source)
        {
            if (source is not { } id)
                return null;
            if (!vertexIds.TryGetValue(id, out var output))
            {
                output = new(vertices.Count);
                vertexIds.Add(id, output);
                vertices.Add(GetVertex(id));
            }
            return output;
        }
    }
}
