// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the square swept turn attachment in blend/fillet_corner/topology/swept_turn.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal bool TryRoundSweptRectangularBossRoot(ReadOnlySpan<BrepEdgeRound> rounds, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? rounded, out BrepFaceId[] made)
    {
        rounded = null;
        made = [];
        if (rounds.Length != 4 || _faces.Length != 11 || _edges.Length != 24 || _vertices.Length != 16 ||
            _loops.Length != 12 || _shells.Length != 2 || _regions.Length != 2 || !IsManifoldSolid ||
            GetMaterialCensus() != (1, 0))
            return false;

        try
        {
            var radius = rounds[0].Radius;
            var reach = Math.Min(Math.Min(tolerance, Tolerance), radius * 1e-8);
            if (!(radius > tolerance && reach > 0))
                return false;
            var selected = new HashSet<BrepEdgeId>();
            foreach (var round in rounds)
                if (round.Radius != radius || !selected.Add(round.Edge))
                    return false;
            if (!TryReadSweptBossRoot(selected, radius, reach, out var plate, out var root, out var axis) ||
                !CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return false;

            var assembly = new SweptBossAssembly(this, reach, cancellationToken);
            var sides = GetLoop(root).Edges.ToArray();
            var corners = new SweptBossCorner[sides.Length];
            for (var i = 0; i < sides.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var prior = sides[(i + sides.Length - 1) % sides.Length];
                var rim = sides[i];
                var original = GetEdge(rim.Edge);
                var vertex = (rim.IsReversed ? original.EndVertex : original.StartVertex)!.Value;
                if (!TryCreateSweptRoundCorner(vertex, new(prior.Edge, radius), new(rim.Edge, radius),
                        out var patch, out _, reach) || patch.CommonFace != plate ||
                    !assembly.TryAppendTurn(vertex, patch, axis, radius, out corners[i]))
                    return false;
            }

            return assembly.TryClose(plate, root, sides, corners, axis, radius, out rounded, out made);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private bool TryReadSweptBossRoot(HashSet<BrepEdgeId> selected, double radius, double reach,
        out BrepFaceId plate, out BrepLoopId root, out Vector3d axis)
    {
        plate = default;
        root = default;
        axis = default;
        var plateIndex = -1;
        for (var i = 0; i < _faces.Length; i++)
        {
            var face = _faces[i];
            if (face is not { Plane: not null, SurfaceLabel: null, ProceduralBlend: null, ProceduralSweep: null,
                    DraftedSurface: null, NativeScrewProvenance: null })
                return false;
            if (face.Loops.Length == 1)
                continue;
            if (face.Loops.Length != 2 || plateIndex >= 0)
                return false;
            plateIndex = i;
        }
        if (plateIndex < 0)
            return false;

        plate = new(plateIndex);
        var plateFace = GetFace(plate);
        root = plateFace.Loops[1];
        var rim = GetLoop(root);
        if (rim.TrimCount != 4 || rim.Edges.Length != 4 || !selected.SetEquals(rim.Edges.ToArray().Select(use => use.Edge)))
            return false;
        var guide = GetEdge(rim.Edges[0].Edge);
        if (guide.StartVertex is not { } start || guide.EndVertex is not { } end)
            return false;
        var origin = GetVertex(start).Point;
        var support = plateFace.Plane!;
        var normal = support.AxisU.Cross(support.AxisV);
        if (ReadOutwardFaceUse(plate).IsReversed)
            normal = normal.Scale(-1);
        if (!Frame3d.TryCreateFromStep(origin, normal, GetVertex(end).Point.OffsetFrom(origin), out var frame) ||
            ReadPocketQuad(plateFace.Loops[0], origin, reach) is not { } outline ||
            ReadPocketQuad(root, origin, reach) is not { } opening)
            return false;
        var coordinates = Array.ConvertAll(_vertices, vertex => frame.ToLocal(vertex.Point));
        var exterior = PocketBounds(outline.Vertices, coordinates);
        var interior = PocketBounds(opening.Vertices, coordinates);
        axis = frame.ZAxis;
        return IsPocketRectangle(outline, exterior, 0, coordinates) && IsPocketRectangle(opening, interior, 0, coordinates) &&
            interior.U.Min - exterior.U.Min > radius + reach && exterior.U.Max - interior.U.Max > radius + reach &&
            interior.V.Min - exterior.V.Min > radius + reach && exterior.V.Max - interior.V.Max > radius + reach;
    }

    private readonly record struct SweptBossCorner(BrepVertexId Pole, BrepEdgeId FirstSection, BrepEdgeId SecondSection,
        BrepEdgeId PlateArc);

    private sealed class SweptBossAssembly(Brep stock, double reach, CancellationToken cancellationToken)
    {
        private readonly BrepVertex[] _newVertices = CollectBossVertices(stock);
        private readonly List<BrepEdge> _newEdges = new(stock._edges);
        private readonly List<BrepLoop> _newLoops = new(stock._loops);
        private readonly List<BrepFace> _newFaces = new(stock._faces);
        private readonly HashSet<BrepEdgeId> _changed = [];
        private readonly HashSet<BrepFaceId> _walls = [];
        private int _nextVertex = stock._vertices.Length;

        internal bool TryAppendTurn(BrepVertexId oldRoot, BrepSweptRoundCorner patch, Vector3d axis, double radius,
            out SweptBossCorner corner)
        {
            corner = default;
            var sheet = patch.Sheet;
            var face = sheet._faces[0];
            var loop = sheet.GetLoop(face.Loops[0]);
            var singular = Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim)
                .Where(trim => trim.SingularVertex.HasValue).ToArray();
            var upright = stock.GetEdge(patch.SideEdge);
            var oldVertex = stock.GetVertex(oldRoot);
            if (singular is not [{ SingularVertex: { } pole }] || oldVertex.MassAttribute is not null ||
                upright is not { CurveLabel: null, MassAttribute: null } || !IsOpenBossEdge(upright) ||
                !_changed.Add(patch.SideEdge) || upright.StartVertex != oldRoot && upright.EndVertex != oldRoot)
                return false;

            var up = upright.StartVertex == oldRoot;
            var distant = (up ? upright.EndVertex : upright.StartVertex)!.Value;
            var offset = stock.GetVertex(distant).Point.OffsetFrom(oldVertex.Point);
            var height = offset.Dot(axis);
            if (!(height - radius > reach) || offset.Cross(axis).Length > reach ||
                !SweptCornerNear(sheet.GetVertex(pole).Point, oldVertex.Point.Along(axis, radius), reach))
                return false;
            _newVertices[oldRoot.Index] = oldVertex with { Point = oldVertex.Point.Along(axis, radius) };
            if (!TryShortenPocketWallEdge(upright, upright.StartVertex!.Value, upright.EndVertex!.Value, up,
                    (height - radius) / height, _newVertices, reach, out var shortened))
                return false;
            _newEdges[patch.SideEdge.Index] = shortened;

            var vertexMap = new BrepVertexId[sheet._vertices.Length];
            for (var i = 0; i < vertexMap.Length; i++)
            {
                if (i == pole.Index)
                    vertexMap[i] = oldRoot;
                else
                {
                    vertexMap[i] = new(_nextVertex);
                    _newVertices[_nextVertex++] = sheet._vertices[i];
                }
            }

            var edgeMap = new BrepEdgeId[sheet._edges.Length];
            for (var i = 0; i < edgeMap.Length; i++)
            {
                var edge = sheet._edges[i];
                edgeMap[i] = AddEdge(edge with
                {
                    StartVertex = vertexMap[edge.StartVertex!.Value.Index],
                    EndVertex = vertexMap[edge.EndVertex!.Value.Index],
                });
            }
            var loopId = new BrepLoopId(_newLoops.Count);
            var trims = new BrepTrim[loop.TrimCount];
            for (var i = 0; i < trims.Length; i++)
            {
                var trim = loop.GetTrim(i);
                trims[i] = trim.Edge is { } edge ? trim with { Edge = edgeMap[edge.Index] } :
                    trim with { SingularVertex = oldRoot };
            }
            _newLoops.Add(new(trims));
            _newFaces.Add(face.WithLoops([loopId]));
            corner = new(oldRoot, edgeMap[patch.FirstSection.Index], edgeMap[patch.SecondSection.Index], edgeMap[patch.CommonArc.Index]);
            return true;
        }

        internal bool TryClose(BrepFaceId plate, BrepLoopId root, BrepEdgeUse[] rims, SweptBossCorner[] corners,
            Vector3d axis, double radius, [NotNullWhen(true)] out Brep? rounded, out BrepFaceId[] made)
        {
            rounded = null;
            made = [];
            if (!AffineSurfaceChart.TryCreate(stock.GetFace(plate).Surface, out var plateChart))
                return false;
            var opening = new List<BrepTrim>(8);
            for (var i = 0; i < rims.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var near = corners[i];
                var far = corners[(i + 1) % corners.Length];
                var nearFoot = OppositeVertex(_newEdges[near.SecondSection.Index], near.Pole);
                var farFoot = OppositeVertex(_newEdges[far.FirstSection.Index], far.Pole);
                var arcFrom = OppositeVertex(_newEdges[near.FirstSection.Index], near.Pole);
                if (!TryAppendBand(plate, rims[i].Edge, near, far, nearFoot, farFoot, axis, radius, out var plateRail) ||
                    !TryAppendPlateTrim(near.PlateArc, arcFrom, plateChart, opening) ||
                    !TryAppendPlateTrim(plateRail, nearFoot, plateChart, opening))
                    return false;
            }
            _newLoops[root.Index] = new(opening.ToArray());

            var shells = new BrepShell[stock._shells.Length];
            var newIds = new BrepFaceId[_newFaces.Count - stock._faces.Length];
            for (var i = 0; i < newIds.Length; i++)
                newIds[i] = new(stock._faces.Length + i);
            for (var i = 0; i < shells.Length; i++)
            {
                var shell = stock._shells[i];
                if (shell.Vertex is not null || !shell.WireEdges.IsEmpty ||
                    shell.AuthoredFaces.Length != stock._faces.Length || shell.Faces.Length != stock._faces.Length)
                    return false;
                var region = stock._regions[shell.Region.Index];
                var added = Array.ConvertAll(newIds, id => new BrepFaceUse(id,
                    _newFaces[id.Index].FirstSideIsReversed ^ !region.IsExterior));
                shells[i] = new(shell.Region, [.. shell.Faces, .. added]);
            }
            var radial = stock._authoredRadialUses is null ? null : new BrepEdgeUseReference[]?[_newEdges.Count];
            if (radial is not null)
            {
                stock._authoredRadialUses!.CopyTo(radial, 0);
                foreach (var rim in rims)
                    radial[rim.Edge.Index] = null;
            }
            var candidate = new Brep(_newVertices, _newEdges.ToArray(), _newLoops.ToArray(), _newFaces.ToArray(),
                shells, stock._regions, radial, tolerance: stock.Tolerance).ReanchorAuthoredRadialUses(cancellationToken);
            if (!candidate.IsManifoldSolid || !candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !candidate.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
                return false;
            foreach (var id in _changed)
            {
                var edgeTolerance = candidate.GetEdge(id).Tolerance;
                var limit = edgeTolerance > 0 ? Math.Min(edgeTolerance, reach) : reach;
                foreach (var use in candidate.GetRadialEdgeUses(id))
                {
                    var faceTolerance = candidate.GetFace(use.Face).Tolerance;
                    if (faceTolerance > 0)
                        limit = Math.Min(limit, faceTolerance);
                }
                if (!candidate.TryBoundEdgeTrimGap(id, limit, out _, cancellationToken))
                    return false;
            }

            cancellationToken.ThrowIfCancellationRequested();
            rounded = candidate;
            made = newIds;
            return true;
        }

        private bool TryAppendBand(BrepFaceId plate, BrepEdgeId rim, SweptBossCorner near, SweptBossCorner far,
            BrepVertexId nearFoot, BrepVertexId farFoot, Vector3d axis, double radius, out BrepEdgeId plateRail)
        {
            plateRail = default;
            var original = stock.GetEdge(rim);
            if (original is not { CurveLabel: null, MassAttribute: null } || !IsOpenBossEdge(original) ||
                OppositeVertex(original, near.Pole) != far.Pole ||
                stock.GetRadialEdgeUses(rim) is not [var first, var second] ||
                first.Face != plate && second.Face != plate)
                return false;
            var wall = first.Face == plate ? second.Face : first.Face;
            var wallFace = stock.GetFace(wall);
            var nearEdge = _newEdges[near.SecondSection.Index];
            var farEdge = _newEdges[far.FirstSection.Index];
            if (wall == plate || !_walls.Add(wall) || wallFace.Loops.Length != 1 ||
                !AffineSurfaceChart.TryCreate(wallFace.Surface, out var wallChart) ||
                nearEdge.Curve is not BSplineCurve nearSection || farEdge.Curve is not BSplineCurve farSection)
                return false;
            if (nearEdge.StartVertex != near.Pole)
                nearSection = nearSection.Reverse();
            if (farEdge.StartVertex != far.Pole)
                farSection = farSection.Reverse();

            var nearPole = _newVertices[near.Pole.Index].Point;
            var move = _newVertices[far.Pole.Index].Point.OffsetFrom(nearPole);
            var nearContact = _newVertices[nearFoot.Index].Point;
            var center = nearContact.Along(axis, radius);
            if (!Frame3d.TryCreate(center, nearPole.OffsetFrom(center), nearContact.OffsetFrom(center), out var frame))
                return false;
            var band = BSplineSurface.CreateExtrusion(nearSection, move, SurfaceParameterAxis.V);
            var bounds = band.ActiveSurfaceBounds;
            if (!band.CreateIsoCurveAtV(bounds.V.Max).FitsAlignedCurve(farSection, reach) ||
                !TryRewritePocketEdge(original, _newVertices[original.StartVertex!.Value.Index].Point,
                    _newVertices[original.EndVertex!.Value.Index].Point, out var upper))
                return false;
            _newEdges[rim.Index] = upper;
            _changed.Add(rim);
            plateRail = AddEdge(MakePocketEdge(_newVertices, nearFoot, farFoot, new(0, 1), original.Tolerance));
            var wallLoop = wallFace.Loops[0];
            var sourceLoop = stock.GetLoop(wallLoop);
            if (sourceLoop is not { TrimCount: 4 } || sourceLoop.Edges.Length != 4)
                return false;
            var wallTrims = new BrepTrim[sourceLoop.TrimCount];
            for (var i = 0; i < wallTrims.Length; i++)
            {
                var old = sourceLoop.GetTrim(i);
                var id = old.Edge!.Value;
                wallTrims[i] = _changed.Contains(id) ? old with { ParameterCurve = PlanarBossLine(id, wallChart) } : old;
            }
            _newLoops[wallLoop.Index] = new(wallTrims);

            var p0 = bounds.Min;
            var p1 = new Point2d(bounds.Max.X, bounds.Min.Y);
            var p2 = bounds.Max;
            var p3 = new Point2d(bounds.Min.X, bounds.Max.Y);
            BrepEdgeUse[] bandLoop =
            [
                BandUse(near.SecondSection, near.Pole, p0, p1),
                BandUse(plateRail, nearFoot, p1, p2),
                BandUse(far.FirstSection, farFoot, p2, p3),
                BandUse(rim, far.Pole, p3, p0),
            ];
            var mid = bounds.Midpoint;
            var (point, du, dv) = band.EvaluateWithDerivatives(mid.X, mid.Y);
            var towardCenter = center.Along(move, .5).OffsetFrom(point);
            var orientation = du.Cross(dv).Dot(towardCenter);
            if (orientation == 0 || !double.IsFinite(orientation))
                return false;
            var loop = new BrepLoopId(_newLoops.Count);
            _newLoops.Add(new(bandLoop));
            _newFaces.Add(new(band, [loop], orientation < 0, surfaceLabel: new CylinderFaceLabel(frame, radius)));
            return true;
        }

        private bool TryAppendPlateTrim(BrepEdgeId id, BrepVertexId from, AffineSurfaceChart chart, List<BrepTrim> trims)
        {
            var edge = _newEdges[id.Index];
            if (edge.StartVertex != from && edge.EndVertex != from)
                return false;
            ICurve3d trim;
            if (edge.Curve is LineSegment3d)
                trim = PlanarBossLine(id, chart);
            else if (edge.Curve is BSplineCurve { Weights.IsEmpty: false } spline)
            {
                var controls = new HomogeneousPoint2d[spline.ControlPoints.Length];
                for (var i = 0; i < controls.Length; i++)
                {
                    var uv = chart.ParametersOf(spline.ControlPoints[i]);
                    var weight = spline.Weights[i];
                    if (!chart.U.Contains(uv.X) || !chart.V.Contains(uv.Y) || !(weight > 0))
                        return false;
                    controls[i] = new(new(uv.X * weight, uv.Y * weight), weight);
                }
                trim = new HomogeneousBSplineCurve2d(spline.Degree, controls, spline.Knots);
            }
            else
                return false;
            trims.Add(new(id, null, edge.StartVertex != from, trim));
            return true;
        }

        private ICurve3d PlanarBossLine(BrepEdgeId id, AffineSurfaceChart chart)
        {
            var edge = _newEdges[id.Index];
            var a = chart.ParametersOf(_newVertices[edge.StartVertex!.Value.Index].Point);
            var b = chart.ParametersOf(_newVertices[edge.EndVertex!.Value.Index].Point);
            return BrepPrimitives.RingIsoTrim(new(a.X, a.Y, 0), new(b.X, b.Y, 0), edge.Interval);
        }

        private BrepEdgeUse BandUse(BrepEdgeId id, BrepVertexId from, Point2d a, Point2d b)
        {
            var edge = _newEdges[id.Index];
            var reverse = edge.StartVertex != from;
            if (reverse)
                (a, b) = (b, a);
            return new(id, reverse, BrepPrimitives.RingIsoTrim(new(a.X, a.Y, 0), new(b.X, b.Y, 0), edge.Interval));
        }

        private BrepEdgeId AddEdge(BrepEdge edge)
        {
            var id = new BrepEdgeId(_newEdges.Count);
            _newEdges.Add(edge);
            _changed.Add(id);
            return id;
        }

        private static BrepVertex[] CollectBossVertices(Brep source)
        {
            var vertices = new BrepVertex[source._vertices.Length + 8];
            source._vertices.CopyTo(vertices, 0);
            return vertices;
        }

        private static bool IsOpenBossEdge(BrepEdge edge) =>
            edge.StartVertex is not null && edge.EndVertex is not null && edge.StartVertex != edge.EndVertex;

        private static BrepVertexId OppositeVertex(BrepEdge edge, BrepVertexId at) =>
            (edge.StartVertex == at ? edge.EndVertex : edge.StartVertex)!.Value;
    }
}
