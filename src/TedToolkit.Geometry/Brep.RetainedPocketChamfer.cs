// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the pocket rail insertion and planar mitre joins in SolidCore's blend executive.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal bool TryChamferRectangularPocketStrip(ReadOnlySpan<BrepEdgeId> selected, double setback,
        double tolerance, CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? result,
        out IReadOnlyList<BrepFaceId> chamferFaces) =>
        TryChamferRectangularPocketStrip(selected, null, setback, setback, tolerance, cancellationToken,
            out result, out chamferFaces);

    internal bool TryChamferRectangularPocketStrip(ReadOnlySpan<BrepEdgeId> selected, BrepFaceId? cap,
        double capSetback, double wallSetback, double tolerance, CancellationToken cancellationToken,
        [NotNullWhen(true)] out Brep? result, out IReadOnlyList<BrepFaceId> chamferFaces)
    {
        result = null;
        chamferFaces = [];
        if (selected.Length != 4 || !(capSetback > tolerance && wallSetback > tolerance) || _faces.Length != 11 || _loops.Length != 12 ||
            _edges.Length != 24 || _vertices.Length != 16 || _shells.Length != 2 ||
            !IsManifoldSolid || GetMaterialCensus() != (1, 0))
            return false;

        try
        {
            var reach = Math.Min(tolerance, Tolerance);
            if (!(reach > 0) || ReadRectangularPocket(selected, capSetback, wallSetback, reach, cancellationToken,
                    readActualFloor: true) is not { } pocket)
                return false;
            var wallHeight = Math.Abs(pocket.Depth - wallSetback);
            var groove = wallSetback > pocket.Depth;
            if (!(wallHeight > tolerance) || cap is { } requested && (pocket.Cap != requested || groove) ||
                !CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return false;

            var frame = pocket.Frame;
            var vertices = new BrepVertex[_vertices.Length + 4];
            _vertices.CopyTo(vertices, 0);
            var shoulders = new Dictionary<BrepVertexId, BrepVertexId>();
            foreach (var corner in pocket.Opening.Vertices)
            {
                var original = GetVertex(corner);
                if (original.MassAttribute is not null)
                    return false;
                var uv = frame.ToLocal(original.Point);
                var du = uv.X == pocket.OpeningBounds.U.Min ? -capSetback : capSetback;
                var dv = uv.Y == pocket.OpeningBounds.V.Min ? -capSetback : capSetback;
                var shoulder = new BrepVertexId(_vertices.Length + shoulders.Count);
                shoulders.Add(corner, shoulder);
                vertices[shoulder.Index] = original with { Point = original.Point.Along(frame.ZAxis, -wallSetback) };
                vertices[corner.Index] = original with { Point = original.Point.Along(frame.XAxis, du).Along(frame.YAxis, dv) };
            }

            var edges = new BrepEdge[_edges.Length + 8];
            _edges.CopyTo(edges, 0);
            var mitres = new Dictionary<BrepEdgeId, BrepEdgeId>();
            var changed = new HashSet<BrepEdgeId>();
            var remainder = wallHeight / pocket.Depth;
            for (var i = 0; i < _edges.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var edge = _edges[i];
                if (edge.StartVertex is not { } start || edge.EndVertex is not { } end)
                    return false;
                var movesStart = shoulders.TryGetValue(start, out var startShoulder);
                var movesEnd = shoulders.TryGetValue(end, out var endShoulder);
                if (!movesStart && !movesEnd)
                    continue;
                var id = new BrepEdgeId(i);
                if (edge is not { CurveLabel: null, MassAttribute: null } || edge.IsNativeBareLine == false ||
                    !IsPocketRimOrMeridian(pocket, start, end, id, pocket.Depth))
                    return false;
                if (movesStart && movesEnd)
                {
                    if (!TryRewritePocketEdge(edge, vertices[start.Index].Point, vertices[end.Index].Point, out edges[i]))
                        return false;
                }
                else
                {
                    var retainedStart = movesStart ? startShoulder : start;
                    var retainedEnd = movesEnd ? endShoulder : end;
                    if (groove)
                    {
                        var rebased = edge with { StartVertex = retainedStart, EndVertex = retainedEnd };
                        if (!TryRewritePocketEdge(rebased, vertices[retainedStart.Index].Point, vertices[retainedEnd.Index].Point, out edges[i]))
                            return false;
                    }
                    else if (!TryShortenPocketWallEdge(edge, retainedStart, retainedEnd, movesStart, remainder,
                                 vertices, reach, out edges[i]))
                        return false;
                    var mitre = new BrepEdgeId(_edges.Length + 4 + mitres.Count);
                    mitres.Add(id, mitre);
                    edges[mitre.Index] = MakePocketEdge(vertices, movesStart ? start : retainedEnd,
                        movesEnd ? end : retainedStart, new(0, 1), edge.Tolerance);
                    changed.Add(mitre);
                }
                changed.Add(id);
            }
            if (mitres.Count != 4 || changed.Count != 12)
                return false;

            var faces = new BrepFace[_faces.Length + 4];
            var loops = new BrepLoop[_loops.Length + 4];
            _faces.CopyTo(faces, 0);
            _loops.CopyTo(loops, 0);
            var radial = _authoredRadialUses is null ? null : new BrepEdgeUseReference[]?[edges.Length];
            if (radial is not null)
                _authoredRadialUses!.CopyTo(radial, 0);
            if (!AffineSurfaceChart.TryCreate(faces[pocket.Cap.Index].Surface, out var capChart))
                return false;
            loops[pocket.Opening.Id.Index] = RewritePocketLoop(pocket.Opening.Id, edges, vertices, capChart);

            var bevels = new BrepFaceId[4];
            for (var i = 0; i < bevels.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var rim = selected[i];
                var oldRim = GetEdge(rim);
                var shoulder = new BrepEdgeId(_edges.Length + i);
                edges[shoulder.Index] = MakePocketEdge(vertices, shoulders[oldRim.StartVertex!.Value],
                    shoulders[oldRim.EndVertex!.Value], oldRim.Interval, oldRim.Tolerance);
                changed.Add(shoulder);
                var bevel = bevels[i] = new(_faces.Length + i);
                var loopId = new BrepLoopId(_loops.Length + i);
                var side = pocket.Sides[i];
                var wall = faces[side.Face.Index];
                var lowerWall = groove
                    ? MakePocketGrooveWall(wall, edges[side.FloorRail.Index], vertices, frame.ZAxis, wallHeight, reach)
                    : wall;
                var across = frame.ZAxis.Add(side.Outward.Scale(capSetback / wallSetback));
                if (lowerWall is null || !AffineSurfaceChart.TryCreate(lowerWall.Surface, out var wallChart) ||
                    MakeRetainedPocketBevel(wall, edges[shoulder.Index], vertices, across,
                        capSetback, wallSetback, reach, loopId) is not { } newBevel ||
                    !AffineSurfaceChart.TryCreate(newBevel.Surface, out var bevelChart))
                    return false;

                var wallLoopId = wall.Loops[0];
                var oldLoop = GetLoop(wallLoopId);
                var wallTrims = Enumerable.Range(0, oldLoop.TrimCount).Select(oldLoop.GetTrim).ToArray();
                var bevelTrims = (BrepTrim[])wallTrims.Clone();
                var rimPosition = Array.FindIndex(wallTrims, trim => trim.Edge == rim);
                if (rimPosition < 0)
                    return false;
                var rimTrim = wallTrims[rimPosition];
                wallTrims[rimPosition] = rimTrim with { Edge = shoulder };
                for (var j = 0; j < bevelTrims.Length; j++)
                {
                    var trim = bevelTrims[j];
                    var use = trim.Edge!.Value;
                    if (use == side.FloorRail)
                        bevelTrims[j] = trim with { Edge = shoulder, IsReversed = !rimTrim.IsReversed };
                    else if (use != rim)
                    {
                        if (!mitres.TryGetValue(use, out var mitre))
                            return false;
                        bevelTrims[j] = trim with { Edge = mitre };
                    }
                }

                loops[wallLoopId.Index] = RewritePocketLoop(new BrepLoop(wallTrims, vertex: null),
                    edges, vertices, wallChart, groove ? null : side.FloorRail);
                loops[loopId.Index] = RewritePocketLoop(new BrepLoop(bevelTrims, vertex: null), edges, vertices, bevelChart);
                faces[side.Face.Index] = lowerWall;
                faces[bevel.Index] = newBevel;
                if (groove)
                    changed.Add(side.FloorRail);
                if (radial is not null && radial[rim.Index] is { } uses)
                    radial[rim.Index] = Array.ConvertAll(uses, use => use.Face == side.Face ? use with { Face = bevel } : use);
            }

            if (AppendPocketBevelsToShells(pocket, bevels) is not { } shells)
                return false;
            var candidate = new Brep(vertices, edges, loops, faces, shells, _regions, radial, tolerance: Tolerance)
                .ReanchorAuthoredRadialUses(cancellationToken);
            if (!candidate.IsManifoldSolid || candidate.GetMaterialCensus() != (1, 0) ||
                !candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return false;
            foreach (var id in changed)
            {
                var edge = candidate.GetEdge(id);
                var limit = edge.Tolerance > 0 ? Math.Min(reach, edge.Tolerance) : reach;
                foreach (var use in candidate.GetRadialEdgeUses(id))
                {
                    var zone = candidate.GetFace(use.Face).Tolerance;
                    if (zone > 0)
                        limit = Math.Min(limit, zone);
                }
                if (!candidate.TryBoundEdgeTrimGap(id, limit, out _, cancellationToken))
                    return false;
            }
            cancellationToken.ThrowIfCancellationRequested();
            chamferFaces = bevels;
            result = candidate;
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }
    }

    private static BrepEdge MakePocketEdge(BrepVertex[] vertices, BrepVertexId start, BrepVertexId end,
        ParameterInterval clock, double tolerance) =>
        new(BrepPrimitives.RingIsoTrim(vertices[start.Index].Point, vertices[end.Index].Point, clock), clock, start, end)
        { Tolerance = tolerance };

    private static bool TryShortenPocketWallEdge(BrepEdge edge, BrepVertexId start, BrepVertexId end, bool movesStart,
        double remainder, BrepVertex[] vertices, double tolerance, out BrepEdge shortened)
    {
        shortened = default;
        var old = edge.Interval;
        var clock = movesStart ? new ParameterInterval(old.Evaluate(1 - remainder), old.Max) :
            new ParameterInterval(old.Min, old.Evaluate(remainder));
        if (!(clock.Length > 0) || edge.IsNativeBareLine == true && edge.NativeLineBasis is null)
            return false;
        var basis = edge.NativeLineBasis;
        var first = Evaluate(clock.Min, SplineKnotSide.Right);
        var last = Evaluate(clock.Max, SplineKnotSide.Left);
        if (!(first.OffsetFrom(vertices[start.Index].Point).Length <= tolerance &&
              last.OffsetFrom(vertices[end.Index].Point).Length <= tolerance))
            return false;
        var segment = new LineSegment3d(first, last).ToBSplineCurve().Reparameterize(clock);
        shortened = (edge with { Curve = segment, Interval = clock, StartVertex = start, EndVertex = end })
            .WithNativeCarrier(edge.IsNativeBareLine, basis);
        return true;

        Point3d Evaluate(double parameter, SplineKnotSide side)
        {
            if (basis is not { } native)
                return edge.Curve.Evaluate(parameter, side);
            var direction = native.End.OffsetFrom(native.Start);
            return new(Math.FusedMultiplyAdd(parameter, direction.X, native.Start.X),
                Math.FusedMultiplyAdd(parameter, direction.Y, native.Start.Y),
                Math.FusedMultiplyAdd(parameter, direction.Z, native.Start.Z));
        }
    }

    private static BrepFace? MakeRetainedPocketBevel(BrepFace wall, BrepEdge shoulder, BrepVertex[] vertices,
        Vector3d across, double capSetback, double wallSetback, double reach, BrepLoopId loop)
    {
        var first = vertices[shoulder.StartVertex!.Value.Index].Point;
        var last = vertices[shoulder.EndVertex!.Value.Index].Point;
        if (!last.OffsetFrom(first).TryGetLengthAndDirection(out var length, out var along))
            return null;
        var wallPlane = wall.Plane!;
        if (along.Cross(across).Dot(wallPlane.AxisU.Cross(wallPlane.AxisV)) < 0)
        {
            first = last;
            along = along.Scale(-1);
        }
        var plane = new PlanarSurface3d(first, along, across);
        // Give affine projection roundoff room at the four chart sides. The trims still delimit the exact bevel.
        var margin = reach / 16;
        return new BrepFace(plane, new(-capSetback - margin, -margin, length + capSetback + margin, wallSetback + margin),
            [loop], wall.FirstSideIsReversed)
            .WithTolerance(wall.Tolerance);
    }

    private static BrepFace? MakePocketGrooveWall(BrepFace wall, BrepEdge floorRail, BrepVertex[] vertices,
        Vector3d up, double height, double reach)
    {
        var first = vertices[floorRail.StartVertex!.Value.Index].Point;
        var last = vertices[floorRail.EndVertex!.Value.Index].Point;
        if (!last.OffsetFrom(first).TryGetLengthAndDirection(out var length, out var along))
            return null;
        var original = wall.Plane!;
        if (along.Cross(up).Dot(original.AxisU.Cross(original.AxisV)) < 0)
        {
            first = last;
            along = along.Scale(-1);
        }

        // The central floor now supports the wall above the valley. Reverse the chart normal
        // while keeping this face's oriented shell uses and original floor-edge occurrence.
        var plane = new PlanarSurface3d(first, along, up.Scale(-1));
        var margin = reach / 16;
        return new BrepFace(plane, new(-margin, -margin, length + margin, height + margin),
            wall.Loops.ToArray(), wall.FirstSideIsReversed).WithTolerance(wall.Tolerance);
    }


    private BrepShell[]? AppendPocketBevelsToShells(RectangularPocket pocket, BrepFaceId[] bevels)
    {
        var shells = new BrepShell[_shells.Length];
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = _shells[i];
            if (shell.Vertex is not null || !shell.WireEdges.IsEmpty || shell.AuthoredFaces.Length != shell.Faces.Length)
                return null;
            var uses = shell.Faces.ToArray();
            var added = new BrepFaceUse[bevels.Length];
            for (var j = 0; j < bevels.Length; j++)
            {
                var wall = pocket.Sides[j].Face;
                var wallUses = Array.FindAll(uses, use => use.Face == wall);
                if (wallUses is not [var wallUse])
                    return null;
                added[j] = new(bevels[j], wallUse.IsReversed);
            }
            shells[i] = new(shell.Region, [.. uses, .. added]);
        }
        return shells;
    }
}
