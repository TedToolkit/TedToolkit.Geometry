// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the spline-neighbor paths of SolidCore's solidcore-ops/src/surface_cvs.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Reads the control surface used to edit a face in this body.</summary>
    /// <param name="face">The face in this snapshot.</param>
    /// <returns>The authored whole-box spline form or the planar Coons patch.</returns>
    public BSplineSurface GetFaceControlSurface(BrepFaceId face) => ReadSelectedControlFace(face).Surface;

    /// <summary>Sets controls on a spline face and follows shared controls across compatible seams.</summary>
    /// <param name="face">The face to edit, using its whole-box spline form or planar Coons patch.</param>
    /// <param name="moves">Absolute positions in application order. The last move of a connected group wins.</param>
    /// <returns>A B-rep with rebuilt affected geometry and the original topology IDs.</returns>
    /// <exception cref="BrepControlSeamMismatchException">A moved row reaches a seam with incompatible controls.</exception>
    /// <exception cref="NotSupportedException">The selected face or an affected neighbor cannot be rebuilt.</exception>
    /// <exception cref="ArithmeticException">The reconstructed boundaries cannot share their edges and vertices.</exception>
    public Brep WithFaceControlPointMoves(BrepFaceId face, ReadOnlySpan<SurfaceControlPointMove> moves)
    {
        var net = ReadSelectedControlFace(face);
        var surface = net.Surface;
        var edited = surface.WithControlPointMoves(moves, Tolerance);
        var selected = new SurfaceControlPointIndex[moves.Length];
        for (var i = 0; i < moves.Length; i++)
            selected[i] = moves[i].Index;
        return ApplyFaceControlEdit(face, net, edited, selected);
    }

    /// <summary>Displaces selected controls on a spline face and follows shared controls across compatible seams.</summary>
    /// <param name="face">The face to edit, using its whole-box spline form or planar Coons patch.</param>
    /// <param name="selected">The selected control indices.</param>
    /// <param name="displacement">The displacement at full influence.</param>
    /// <param name="falloff">The influence within the selected face. Adjacent faces follow at their tied controls.</param>
    /// <returns>A B-rep with rebuilt affected geometry and the original topology IDs.</returns>
    public Brep MoveFaceControlPoints(BrepFaceId face, ReadOnlySpan<SurfaceControlPointIndex> selected, Vector3d displacement,
        SurfaceControlFalloff falloff = default)
    {
        var net = ReadSelectedControlFace(face, softSelection: true);
        return ApplySoftFaceControlEdit(face, net, net.Surface.GetControlPointInfluences(selected, falloff), displacement);
    }

    /// <summary>Displaces selected control lines on a spline face and follows shared controls across compatible seams.</summary>
    /// <param name="face">The face to edit, using its whole-box spline form or planar Coons patch.</param>
    /// <param name="fixedAxis">U selects rows and V selects columns.</param>
    /// <param name="selected">The selected line indices.</param>
    /// <param name="displacement">The displacement at full influence.</param>
    /// <param name="falloff">The influence within the selected face. Adjacent faces follow at their tied controls.</param>
    /// <returns>A B-rep with rebuilt affected geometry and the original topology IDs.</returns>
    public Brep MoveFaceControlLines(BrepFaceId face, SurfaceParameterAxis fixedAxis, ReadOnlySpan<int> selected,
        Vector3d displacement, SurfaceControlFalloff falloff = default)
    {
        var net = ReadSelectedControlFace(face, softSelection: true);
        return ApplySoftFaceControlEdit(face, net, net.Surface.GetControlLineInfluences(fixedAxis, selected, falloff), displacement);
    }

    private Brep ApplySoftFaceControlEdit(BrepFaceId face, ControlNetFace net, double[] influences, Vector3d displacement)
    {
        var surface = net.Surface;
        var edited = surface.DisplaceControlNet(influences, displacement, Tolerance);
        var width = surface.ControlPointCountV;
        var selected = new HashSet<SurfaceControlPointIndex>();
        for (var i = 0; i < influences.Length; i++)
            if (influences[i] > 0)
                selected.Add(new(i / width, i % width));
        foreach (var group in surface.GetTiedControlPoints(Tolerance))
            if (group.Any(selected.Contains))
                selected.UnionWith(group);
        return ApplyFaceControlEdit(face, net, edited, selected.OrderBy(index => index.U).ThenBy(index => index.V).ToArray(), selected);
    }

    private ControlNetFace ReadSelectedControlFace(BrepFaceId id, bool softSelection = false)
    {
        var face = RequireFaceForQuery(id);
        // surface_cvs.rs::face_sheet keeps a spline record on its authored chart,
        // even when its trimmed support happens to lie in a plane.
        if (face.Plane is not { } plane)
        {
            var sides = ReadSplineFaceSides(face, allowAnalyticForm: true);
            CheckSelectionSize(face.NurbsForm);
            return new(face.NurbsForm, sides, face.SurfaceLabel is null ? null : CreateEditableControlSheet(id));
        }
        if (face.Loops.Length != 1)
            throw new NotSupportedException("An editable planar face requires one outer loop.");
        var sheet = CreatePlanarControlSheet(face, plane);
        var (surface, chart) = sheet.ReadSplineSheetSides();
        CheckSelectionSize(surface);
        var original = GetLoop(face.Loops[0]);
        for (var i = 0; i < original.TrimCount; i++)
            chart[i] = chart[i] with { Trim = original.GetTrim(i) };
        if (original.TrimCount < chart.Length)
        {
            var first = original.GetTrim(0);
            var edge = GetEdge(first.Edge!.Value);
            var pole = first.IsReversed ? edge.EndVertex : edge.StartVertex;
            if (pole is null)
                throw new NotSupportedException("The triangular face needs a vertex at its first corner.");
            chart[^1] = chart[^1] with { Trim = chart[^1].Trim with { SingularVertex = pole } };
        }
        return new(surface, chart, sheet, ChangesChart: true);

        void CheckSelectionSize(BSplineSurface spline)
        {
            if (softSelection && spline.ControlPoints.Length > 1 << 20)
                throw new ArgumentException("The control net is too large for a soft selection.", nameof(id));
        }
    }

    private Brep ApplyFaceControlEdit(BrepFaceId face, ControlNetFace net, BSplineSurface edited, IReadOnlyList<SurfaceControlPointIndex> selected,
        HashSet<SurfaceControlPointIndex>? preservedSoftPositions = null)
    {
        if (selected.Count == 0)
            return this;
        var faces = ReadControlFaces();
        faces[face.Index] = net;
        var moves = FollowControlMoves(face, edited, selected, faces);
        return RebuildControlFaces(face, edited, faces, moves, preservedSoftPositions);
    }

    private Dictionary<int, Dictionary<SurfaceControlPointIndex, Point3d>> FollowControlMoves(BrepFaceId face, BSplineSurface edited,
        IReadOnlyList<SurfaceControlPointIndex> selected, ControlNetFace?[] faces)
    {
        var seams = new Dictionary<BrepEdgeId, ControlSeamEdge?>();
        var ownTies = new Dictionary<int, Dictionary<SurfaceControlPointIndex, ImmutableArray<SurfaceControlPointIndex>>>();
        var moved = new Dictionary<int, Dictionary<SurfaceControlPointIndex, Point3d>>();
        var todo = new Stack<(BrepFaceId Face, SurfaceControlPointIndex Index)>();
        var width = edited.ControlPointCountV;
        for (var i = selected.Count - 1; i >= 0; i--)
        {
            var seed = selected[i];
            var to = edited.ControlPoints[seed.U * width + seed.V];
            todo.Push((face, seed));
            while (todo.TryPop(out var point))
            {
                if (!moved.TryGetValue(point.Face.Index, out var positions))
                    moved.Add(point.Face.Index, positions = []);
                if (!positions.TryAdd(point.Index, to))
                    continue;

                var net = faces[point.Face.Index]!;
                if (!ownTies.TryGetValue(point.Face.Index, out var local))
                {
                    ownTies.Add(point.Face.Index, local = []);
                    foreach (var group in net.Surface.GetTiedControlPoints(Tolerance))
                        foreach (var index in group)
                            local.Add(index, group);
                }
                if (local.TryGetValue(point.Index, out var tied))
                    foreach (var index in tied)
                        todo.Push((point.Face, index));

                foreach (var side in net.Sides)
                {
                    if (side.Trim.Edge is not { } edge || !ControlOnSide(point.Index, side.Side, net.Surface))
                        continue;
                    if (!seams.TryGetValue(edge, out var seam))
                        seams.Add(edge, seam = ReadControlSeam(edge, faces));
                    if (seam is not { } match)
                        continue;
                    if (match.Result.Match.Mismatch is { } mismatch)
                        throw new BrepControlSeamMismatchException(edge, mismatch);
                    var first = point.Face == match.Result.FirstFace;
                    var pairs = match.Result.Match.Pairs;
                    var ordinal = AlongSide(point.Index, first ? match.FirstSide : match.SecondSide);
                    var forward = first || AlongSide(pairs[0].Second, match.SecondSide) == 0;
                    var pair = pairs[forward ? ordinal : pairs.Length - 1 - ordinal];
                    todo.Push(first ? (match.Result.SecondFace, pair.Second) : (match.Result.FirstFace, pair.First));
                }
            }
        }
        return moved;
    }

    private Brep RebuildControlFaces(BrepFaceId first, BSplineSurface edited, ControlNetFace?[] inputs,
        Dictionary<int, Dictionary<SurfaceControlPointIndex, Point3d>> moves, HashSet<SurfaceControlPointIndex>? preservedSoftPositions)
    {
        var faces = (BrepFace[])_faces.Clone();
        var edges = (BrepEdge[])_edges.Clone();
        var vertices = (BrepVertex[])_vertices.Clone();
        var loops = (BrepLoop[])_loops.Clone();
        var edgeUses = new Dictionary<BrepEdgeId, int>();
        var movedVertices = new HashSet<BrepVertexId>();
        foreach (var face in moves.Keys.OrderBy(id => id == first.Index ? -1 : id))
        {
            var net = inputs[face]!;
            var start = face == first.Index ? edited : net.Surface;
            var points = start.ControlPoints.ToArray();
            foreach (var (index, position) in moves[face])
                if (face != first.Index || preservedSoftPositions?.Contains(index) != true)
                    points[index.U * start.ControlPointCountV + index.V] = position;
            var surface = BSplineSurface.CreateUnclamped(start.DegreeU, start.DegreeV, points, start.KnotsU, start.KnotsV, start.Weights);
            var isolated = (net.EditableSheet ?? UntrimFace(new(face))).WithSplineSheetControlSurface(surface);
            var boundary = isolated._loops[0];
            var trims = new BrepTrim[net.Sides.Length];
            for (var i = 0; i < trims.Length; i++)
            {
                var side = net.Sides[i];
                trims[i] = side.Trim;
                var touched = moves[face].Keys.Any(index => ControlOnSide(index, side.Side, surface));
                if (!touched && !net.ChangesChart)
                    continue;
                var replacement = boundary.GetTrim(i);
                if (side.Trim.Edge is { } id && replacement.Edge is { } localEdge)
                {
                    var candidate = isolated.GetEdge(localEdge);
                    var uv = (BSplineCurve)replacement.ParameterCurve;
                    if (side.Trim.IsReversed != replacement.IsReversed)
                    {
                        candidate = candidate with { Curve = ((BSplineCurve)candidate.Curve).Reverse() };
                        uv = uv.Reverse();
                    }
                    if (!touched)
                    {
                        trims[i] = side.Trim with { ParameterCurve = RechartKeptControlEdge(_edges[id.Index], uv, surface, id) };
                        continue;
                    }
                    if (!edgeUses.TryGetValue(id, out var count))
                    {
                        var original = _edges[id.Index];
                        edges[id.Index] = candidate with { StartVertex = original.StartVertex, EndVertex = original.EndVertex,
                            Tolerance = Math.Max(candidate.Tolerance, original.Tolerance) };
                        AssignVertex(original.StartVertex!.Value, candidate.Curve.Evaluate(candidate.Interval.Min));
                        AssignVertex(original.EndVertex!.Value, candidate.Curve.Evaluate(candidate.Interval.Max));
                    }
                    else
                    {
                        var shared = edges[id.Index];
                        uv = uv.Reparameterize(shared.Interval);
                        var tolerance = Math.Max(Tolerance, _edges[id.Index].Tolerance);
                        if (!shared.Curve.TryBoundLiftGap(uv, surface, out var gap, shared.Interval,
                                resolution: tolerance, sufficientBound: tolerance) || gap > tolerance)
                            throw new ArithmeticException($"The edited trims of edge {id.Index} no longer lift to one curve.");
                        edges[id.Index] = shared with { Tolerance = Math.Max(shared.Tolerance, gap) };
                    }
                    edgeUses[id] = count + 1;
                    trims[i] = side.Trim with { ParameterCurve = uv };
                }
                else if (side.Trim.SingularVertex is { } pole && replacement.SingularVertex is { } localPole)
                {
                    AssignVertex(pole, isolated.GetVertex(localPole).Point);
                    trims[i] = side.Trim with { ParameterCurve = replacement.ParameterCurve };
                }
            }
            var originalFace = _faces[face];
            var loop = originalFace.Loops[0];
            faces[face] = new(surface, [loop], originalFace.FirstSideIsReversed,
                modeledDomain: net.ChangesChart ? null : originalFace.ModeledDomain);
            loops[loop.Index] = new(trims);
        }

        RebuildPlanarControlNeighbors(faces, edges, vertices, loops, moves.Keys, edgeUses, movedVertices);
        if (movedVertices.Count != 0)
            for (var i = 0; i < edges.Length; i++)
            {
                var edge = edges[i];
                CheckEndpoint(edge.StartVertex, edge.Interval.Min, edge, i);
                CheckEndpoint(edge.EndVertex, edge.Interval.Max, edge, i);
            }
        return new(vertices, edges, loops, faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);

        void AssignVertex(BrepVertexId id, Point3d point)
        {
            if (movedVertices.Add(id))
            {
                if (vertices[id.Index].Point != point)
                    vertices[id.Index] = new(point);
            }
            else if (vertices[id.Index].Point.OffsetFrom(point).Length > Tolerance)
                throw new ArithmeticException($"The edited edges separate at vertex {id.Index}.");
        }

        void CheckEndpoint(BrepVertexId? id, double parameter, BrepEdge edge, int index)
        {
            if (id is { } vertex && movedVertices.Contains(vertex) &&
                edge.Curve.Evaluate(parameter).OffsetFrom(vertices[vertex.Index].Point).Length >
                Math.Max(vertices[vertex.Index].Tolerance, Math.Max(edge.Tolerance, Tolerance)))
                throw new NotSupportedException($"Edge {index} cannot follow the moved vertex {vertex.Index}.");
        }
    }

    private static bool ControlOnSide(SurfaceControlPointIndex index, SurfaceBoundarySides side, BSplineSurface surface) => side switch
    {
        SurfaceBoundarySides.MinimumU => index.U == 0,
        SurfaceBoundarySides.MaximumU => index.U == surface.ControlPointCountU - 1,
        SurfaceBoundarySides.MinimumV => index.V == 0,
        _ => index.V == surface.ControlPointCountV - 1,
    };

    private static int AlongSide(SurfaceControlPointIndex index, SurfaceBoundarySides side) =>
        side is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MaximumU ? index.V : index.U;
}
