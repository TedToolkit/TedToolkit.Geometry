// Adapts the exact planar continuation in SolidCore's blend/fillet_removal.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    /// <summary>Removes a round from a closed solid and restores the sharp edge.</summary>
    /// <param name="body">The source B-rep.</param>
    /// <param name="face">The round face in the source snapshot.</param>
    /// <param name="sharpened">The new solid on success.</param>
    /// <param name="sharpEdge">The restored edge ID in the new solid on success.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for recognizing the supports and straight edges.</param>
    /// <returns>True when the adjacent faces and edges permit an exact removal.</returns>
    /// <remarks>Four-sided rounds require planar supports and ends with straight continuations.
    /// Ring rounds support coaxial analytic faces and planar cuts of spline extrusions.</remarks>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face ID or tolerance is invalid.</exception>
    public static bool TryRemoveRound(Brep body, BrepFaceId face, [NotNullWhen(true)] out Brep? sharpened,
        out BrepEdgeId sharpEdge, double tolerance = 1e-8)
    {
        ArgumentNullException.ThrowIfNull(body);
        if ((uint)face.Index >= (uint)body.Faces.Length)
            throw new ArgumentOutOfRangeException(nameof(face));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        sharpened = null;
        sharpEdge = default;
        var round = body.GetFace(face);
        if (!body.IsManifoldSolid)
            return false;
        try
        {
            if (TryRemoveRingRound(body, face, round, tolerance, out sharpened, out sharpEdge))
                return true;
            if (round.Loops.Length != 1)
                return false;
            var loop = body.GetLoop(round.Loops[0]);
            return loop.TrimCount == 4 && loop.Edges.Length == 4 &&
                TryRemovePlanarRound(body, face, round, loop.Edges.ToArray(), tolerance, out sharpened, out sharpEdge);
        }
        catch (ArithmeticException)
        {
            return false;
        }
        catch (ArgumentException)
        {
            return false;
        }
    }

    private static bool TryRemovePlanarRound(Brep body, BrepFaceId selected, BrepFace round, BrepEdgeUse[] boundary,
        double tolerance, [NotNullWhen(true)] out Brep? sharpened, out BrepEdgeId sharpEdge)
    {
        sharpened = null;
        sharpEdge = default;
        var neighbors = new BrepFaceId[4];
        var charts = new AffineSurfaceChart[4];
        var tangent = new bool[4];
        var removed = boundary.Select(use => use.Edge).ToHashSet();
        if (removed.Count != 4)
            return false;
        for (var i = 0; i < boundary.Length; i++)
        {
            var neighbor = FindRoundNeighbor(body, selected, boundary[i].Edge);
            if (neighbor is not { } face || !AffineSurfaceChart.TryCreate(body.GetFace(face).Surface, out charts[i]))
                return false;
            neighbors[i] = face;
            tangent[i] = FollowsLine(boundary[i].Edge) &&
                IsRoundTangent(round.Surface, boundary[i].ParameterCurve, charts[i].Frame, tolerance);
        }
        if (neighbors.Distinct().Count() != 4)
            return false;
        var rail = tangent[0] && tangent[2] && !tangent[1] && !tangent[3] ? 0 :
            tangent[1] && tangent[3] && !tangent[0] && !tangent[2] ? 1 : -1;
        if (rail < 0)
            return false;
        var opposite = rail + 2;
        var low = DirectedVertices(boundary[rail]);
        var high = DirectedVertices(boundary[opposite]);
        if (new[] { low.Start, low.End, high.Start, high.End }.Distinct().Count() != 4)
            return false;
        var planeA = ReadPlane(rail);
        var planeB = ReadPlane(opposite);
        if (!TryRestoreEnd((rail + 3) % 4, low.Start, high.End, out var start) ||
            !TryRestoreEnd(rail + 1, low.End, high.Start, out var end) ||
            !(end.OffsetFrom(start).Length > tolerance))
            return false;

        var vertexMap = new BrepVertexId[body.Vertices.Length];
        var vertices = new List<BrepVertex>(body.Vertices.Length - 2);
        for (var i = 0; i < body.Vertices.Length; i++)
        {
            if (i == high.Start.Index || i == high.End.Index)
                continue;
            vertexMap[i] = new(vertices.Count);
            var vertex = body.Vertices[i];
            vertices.Add(i == low.Start.Index ? vertex with { Point = start } : i == low.End.Index ? vertex with { Point = end } : vertex);
        }
        vertexMap[high.Start.Index] = vertexMap[low.End.Index];
        vertexMap[high.End.Index] = vertexMap[low.Start.Index];
        var sharp = new BrepEdgeId(0);
        var edges = new List<BrepEdge>(body.Edges.Length - 3)
        {
            new(new LineSegment3d(start, end), new(0, 1), vertexMap[low.Start.Index], vertexMap[low.End.Index]),
        };
        var edgeMap = new BrepEdgeId[body.Edges.Length];
        var changed = new bool[body.Edges.Length];
        for (var i = 0; i < body.Edges.Length; i++)
        {
            if (removed.Contains(new(i)))
                continue;
            edgeMap[i] = new(edges.Count);
            var source = body.Edges[i];
            var a = Remap(source.StartVertex);
            var b = Remap(source.EndVertex);
            var edge = source with { StartVertex = a, EndVertex = b };
            if (a is { } head && b is { } tail &&
                (AtRestoredEnd(head) || AtRestoredEnd(tail)))
            {
                changed[i] = true;
                edge = edge with { Curve = new LineSegment3d(vertices[head.Index].Point, vertices[tail.Index].Point),
                    CurveLabel = null, Interval = new(0, 1) };
            }
            edges.Add(edge);
        }

        var faceMap = new BrepFaceId[body.Faces.Length];
        var faces = new List<BrepFace>(body.Faces.Length - 1);
        var loops = new List<BrepLoop>(body.Loops.Length - 1);
        for (var i = 0; i < body.Faces.Length; i++)
        {
            if (i == selected.Index)
                continue;
            var id = new BrepFaceId(i);
            var face = body.GetFace(id);
            var neighbor = Array.IndexOf(neighbors, id);
            var chart = neighbor < 0 ? default : charts[neighbor];
            var domain = face.Surface.ActiveSurfaceBounds;
            var lookup = new BrepLoopId[face.Loops.Length];
            for (var j = 0; j < lookup.Length; j++)
            {
                var old = body.GetLoop(face.Loops[j]);
                var trims = new List<BrepTrim>(old.TrimCount);
                for (var k = 0; k < old.TrimCount; k++)
                {
                    var trim = old.GetTrim(k);
                    if (trim.Edge is not { } original)
                    {
                        if (trim.SingularVertex is { } pole && AtRestoredEnd(vertexMap[pole.Index]))
                            return false;
                        trims.Add(trim with { SingularVertex = Remap(trim.SingularVertex) });
                        continue;
                    }
                    if (original == boundary[rail].Edge || original == boundary[opposite].Edge)
                    {
                        var reversed = original == boundary[rail].Edge ? boundary[rail].IsReversed : !boundary[opposite].IsReversed;
                        trims.Add(new(sharp, null, trim.IsReversed ^ reversed, Project(edges[sharp.Index])));
                    }
                    else if (!removed.Contains(original))
                    {
                        var current = edgeMap[original.Index];
                        if (changed[original.Index] && neighbor < 0)
                            return false;
                        var uv = changed[original.Index] ? Project(edges[current.Index]) : trim.ParameterCurve;
                        trims.Add(trim with { Edge = current, ParameterCurve = uv });
                    }
                }
                if (old.Vertex is { } point && AtRestoredEnd(vertexMap[point.Index]))
                    return false;
                lookup[j] = new(loops.Count);
                loops.Add(new(trims.ToArray(), Remap(old.Vertex)));
            }
            faceMap[i] = new(faces.Count);
            faces.Add(domain == face.Surface.ActiveSurfaceBounds ? face.WithLoops(lookup) :
                new(ReadSurface(face, chart), domain, lookup, face.FirstSideIsReversed, face.MassAttribute));

            LineSegment3d Project(BrepEdge edge)
            {
                var a = chart.ParametersOf(vertices[edge.StartVertex!.Value.Index].Point);
                var b = chart.ParametersOf(vertices[edge.EndVertex!.Value.Index].Point);
                domain = domain.Include(a).Include(b);
                return new(new(a.X, a.Y, 0), new(b.X, b.Y, 0));
            }
        }

        var shells = Array.ConvertAll(body.Shells.ToArray(), shell => new BrepShell(shell.Region,
            shell.Faces.ToArray().Where(use => use.Face != selected).Select(use => use with { Face = faceMap[use.Face.Index] }).ToArray(),
            shell.WireEdges.ToArray().Select(edge => edgeMap[edge.Index]).ToArray(), Remap(shell.Vertex)));
        var result = new Brep(vertices.ToArray(), edges.ToArray(), loops.ToArray(), faces.ToArray(), shells, body.Regions.ToArray(),
            tolerance: body.Tolerance);
        if (!result.IsManifoldSolid)
            return false;
        sharpened = result;
        sharpEdge = sharp;
        return true;

        Plane3d ReadPlane(int index) => new(charts[index].Frame.Origin, charts[index].Frame.ZAxis);

        bool FollowsLine(BrepEdgeId id)
        {
            var edge = body.GetEdge(id);
            return edge.StartVertex is { } a && edge.EndVertex is { } b &&
                FollowsBoxSegment(edge, body.GetVertex(a).Point, body.GetVertex(b).Point, tolerance);
        }

        (BrepVertexId Start, BrepVertexId End) DirectedVertices(BrepEdgeUse use)
        {
            var edge = body.GetEdge(use.Edge);
            return use.IsReversed ? (edge.EndVertex!.Value, edge.StartVertex!.Value) :
                (edge.StartVertex!.Value, edge.EndVertex!.Value);
        }

        bool TryRestoreEnd(int side, BrepVertexId a, BrepVertexId b, out Point3d point)
        {
            var origin = body.GetVertex(a).Point;
            var cap = ReadPlane(side);
            var found = Recenter(planeA).TryIntersect(Recenter(planeB), Recenter(cap), out var offset);
            point = origin.Along(offset.OffsetFrom(default), 1);
            return found && point.IsFinite && CanContinue(a, point) && CanContinue(b, point);

            Plane3d Recenter(Plane3d plane) => plane with { Origin = plane.Origin.OffsetFrom(origin).AsPoint() };
        }

        bool CanContinue(BrepVertexId vertex, Point3d target)
        {
            var run = -1;
            for (var i = 0; i < body.Edges.Length; i++)
            {
                var edge = body.Edges[i];
                if (edge.StartVertex != vertex && edge.EndVertex != vertex || removed.Contains(new(i)))
                    continue;
                if (run >= 0)
                    return false;
                run = i;
            }
            if (run < 0 || !FollowsLine(new(run)))
                return false;
            var side = body.Edges[run];
            var from = body.GetVertex(vertex).Point;
            var incident = (side.StartVertex == vertex ? side.EndVertex : side.StartVertex)!.Value;
            var vector = from.OffsetFrom(body.GetVertex(incident).Point);
            var displacement = target.OffsetFrom(from);
            if (!vector.TryNormalizeDirection(out var direction))
                return false;
            var along = displacement.Dot(direction);
            return along >= 0 && displacement.Subtract(direction.Scale(along)).Length <= tolerance;
        }

        BrepVertexId? Remap(BrepVertexId? old) => old is { } id ? vertexMap[id.Index] : null;

        bool AtRestoredEnd(BrepVertexId vertex) => vertex == vertexMap[low.Start.Index] || vertex == vertexMap[low.End.Index];
    }

    private static BrepFaceId? FindRoundNeighbor(Brep body, BrepFaceId round, BrepEdgeId edge)
    {
        BrepFaceId? result = null;
        for (var i = 0; i < body.Faces.Length; i++)
        {
            var id = new BrepFaceId(i);
            if (id == round)
                continue;
            foreach (var loop in body.GetFace(id).Loops)
            foreach (var use in body.GetLoop(loop).Edges)
            {
                if (use.Edge != edge)
                    continue;
                if (result.HasValue)
                    return null;
                result = id;
            }
        }
        return result;
    }

    private static bool IsRoundTangent(BSplineSurface surface, ICurve3d trim, Frame3d plane, double tolerance)
    {
        var domain = new ParameterInterval(trim.DomainStart, trim.DomainEnd);
        foreach (var fraction in new[] { .25, .5, .75 })
        {
            var uv = trim.Evaluate(domain.Evaluate(fraction));
            var (point, u, v) = surface.EvaluateWithDerivatives(uv.X, uv.Y);
            if (Math.Abs(plane.ToLocal(point).Z) > tolerance || !u.Cross(v).TryNormalizeDirection(out var direction) ||
                1 - Math.Abs(plane.ZAxis.Dot(direction)) > AngularRoundoff)
                return false;
        }
        return true;
    }

    private static PlanarSurface3d ReadSurface(BrepFace face, AffineSurfaceChart chart)
    {
        if (face.Plane is { } plane)
            return plane;
        var u = chart.Frame.XAxis.Scale(chart.AlongU / chart.U.Length);
        var v = chart.Frame.XAxis.Scale(chart.AcrossV / chart.V.Length).Add(chart.Frame.YAxis.Scale(chart.AlongV / chart.V.Length));
        return new(chart.Frame.Origin.Along(u, -chart.U.Min).Along(v, -chart.V.Min), u, v);
    }
}
