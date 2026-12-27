// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the full-depth planar rail intersections in SolidCore's blend executive insertion.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal bool TryChamferFullDepthRectangularPocket(ReadOnlySpan<BrepEdgeId> selected, double setback,
        double tolerance, CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? result,
        out IReadOnlyList<BrepFaceId> chamferFaces)
    {
        result = null;
        chamferFaces = [];
        if (selected.Length != 4 || !(setback > tolerance) || _faces.Length != 11 || _loops.Length != 12 ||
            _edges.Length != 24 || _vertices.Length != 16 || !IsManifoldSolid || GetMaterialCensus() != (1, 0))
            return false;

        try
        {
            var reach = Math.Min(tolerance, Tolerance);
            if (!(reach > 0) || ReadRectangularPocket(selected, setback, setback, reach, cancellationToken) is not { } pocket ||
                !CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return false;

            var frame = pocket.Frame;
            var vertices = _vertices.ToArray();
            foreach (var corner in pocket.Opening.Vertices)
            {
                var original = vertices[corner.Index];
                var local = frame.ToLocal(original.Point);
                if (original.MassAttribute is not null)
                    return false;
                var u = local.X == pocket.OpeningBounds.U.Min ? -setback : setback;
                var v = local.Y == pocket.OpeningBounds.V.Min ? -setback : setback;
                vertices[corner.Index] = original with { Point = original.Point.Along(frame.XAxis, u).Along(frame.YAxis, v) };
            }

            var edges = _edges.ToArray();
            var changed = new HashSet<BrepEdgeId>();
            for (var i = 0; i < edges.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var prior = edges[i];
                if (prior.StartVertex is not { } start || prior.EndVertex is not { } end)
                    return false;
                var a = vertices[start.Index].Point;
                var b = vertices[end.Index].Point;
                if (a == _vertices[start.Index].Point && b == _vertices[end.Index].Point)
                    continue;
                if (prior is not { CurveLabel: null, MassAttribute: null } || prior.IsNativeBareLine == false ||
                    !IsPocketRimOrMeridian(pocket, start, end, new(i), setback) ||
                    !TryRewritePocketEdge(prior, a, b, out edges[i]))
                    return false;
                changed.Add(new(i));
            }
            if (changed.Count != 8)
                return false;

            var loops = _loops.ToArray();
            var faces = _faces.ToArray();
            if (!AffineSurfaceChart.TryCreate(faces[pocket.Cap.Index].Surface, out var capChart))
                return false;
            loops[pocket.Opening.Id.Index] = RewritePocketLoop(pocket.Opening.Id, edges, vertices, capChart);
            for (var i = 0; i < pocket.Sides.Length; i++)
            {
                var side = pocket.Sides[i];
                var oldWall = faces[side.Face.Index];
                var floorRail = edges[side.FloorRail.Index];
                var first = vertices[floorRail.StartVertex!.Value.Index].Point;
                var last = vertices[floorRail.EndVertex!.Value.Index].Point;
                var across = frame.ZAxis.Add(side.Outward);
                var direction = last.OffsetFrom(first);
                if (!direction.TryGetLengthAndDirection(out var length, out var along))
                    return false;

                var oldPlane = oldWall.Plane!;
                if (along.Cross(across).Dot(oldPlane.AxisU.Cross(oldPlane.AxisV)) < 0)
                {
                    first = last;
                    along = along.Scale(-1);
                }

                // The lower rail is held. The upper rail moves one setback sideways
                // and extends by one setback at each end to meet the adjacent bevels.
                var plane = new PlanarSurface3d(first, along, across);
                var bevel = new BrepFace(plane, new(-setback, 0, length + setback, setback),
                    oldWall.Loops.ToArray(), oldWall.FirstSideIsReversed).WithTolerance(oldWall.Tolerance);
                if (!AffineSurfaceChart.TryCreate(bevel.Surface, out var bevelChart))
                    return false;
                var loop = bevel.Loops[0];
                loops[loop.Index] = RewritePocketLoop(loop, edges, vertices, bevelChart);
                faces[side.Face.Index] = bevel;
                changed.Add(side.FloorRail);
            }

            var candidate = new Brep(vertices, edges, loops, faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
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
            chamferFaces = Array.ConvertAll(pocket.Sides, static side => side.Face);
            result = candidate;
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }
    }

    private RectangularPocket? ReadRectangularPocket(ReadOnlySpan<BrepEdgeId> selected, double capSetback, double wallSetback,
        double tolerance, CancellationToken cancellationToken, bool readActualFloor = false, double stationError = 0)
    {
        var cap = -1;
        for (var i = 0; i < _faces.Length; i++)
        {
            if (_faces[i] is not { Plane: not null, SurfaceLabel: null, ProceduralBlend: null,
                    ProceduralSweep: null, DraftedSurface: null, NativeScrewProvenance: null })
                return null;
            if (_faces[i].Loops.Length == 1)
                continue;
            if (cap >= 0 || _faces[i].Loops.Length != 2)
                return null;
            cap = i;
        }
        if (cap < 0 || _faces[cap].MassAttribute is not null)
            return null;

        var face = _faces[cap];
        var topPlane = face.Plane!;
        var picked = selected.ToArray();
        var pickedSet = picked.ToHashSet();
        if (pickedSet.Count != 4 || GetEdge(picked[0]).StartVertex is not { } anchor ||
            GetEdge(picked[0]).EndVertex is not { } end)
            return null;
        var origin = GetVertex(anchor).Point;
        var normal = topPlane.AxisU.Cross(topPlane.AxisV);
        var x = GetVertex(end).Point.OffsetFrom(origin);
        if (!Frame3d.TryCreateFromStep(origin, normal, x, out var frame))
            return null;
        var coordinates = Array.ConvertAll(_vertices, vertex => frame.ToLocal(vertex.Point));
        if (coordinates.All(point => point.Z >= -stationError))
        {
            if (!Frame3d.TryCreateFromStep(origin, normal.Scale(-1), x, out frame))
                return null;
            coordinates = Array.ConvertAll(_vertices, vertex => frame.ToLocal(vertex.Point));
        }
        if (stationError > 0)
            AlignTrayStations(coordinates, stationError);
        var bottom = coordinates.Min(point => point.Z);
        if (coordinates.Any(point => !point.IsFinite || point.Z > 0) || !(bottom < -wallSetback - tolerance))
            return null;
        var floorLevel = readActualFloor
            ? coordinates.Where(point => point.Z < 0 && point.Z > bottom).Select(point => point.Z).DefaultIfEmpty(0).Max()
            : -wallSetback;
        if (readActualFloor && !(bottom < floorLevel && floorLevel < 0))
            return null;

        if (ReadPocketQuad(face.Loops[0], origin, tolerance) is not { } outer ||
            ReadPocketQuad(face.Loops[1], origin, tolerance) is not { } opening ||
            !pickedSet.SetEquals(opening.Edges))
            return null;
        var exteriorBounds = PocketBounds(outer.Vertices, coordinates);
        var openingBounds = PocketBounds(opening.Vertices, coordinates);
        if (!IsPocketRectangle(outer, exteriorBounds, 0, coordinates) ||
            !IsPocketRectangle(opening, openingBounds, 0, coordinates) ||
            !(openingBounds.U.Min - exteriorBounds.U.Min > capSetback + tolerance &&
              openingBounds.V.Min - exteriorBounds.V.Min > capSetback + tolerance &&
              exteriorBounds.U.Max - openingBounds.U.Max > capSetback + tolerance &&
              exteriorBounds.V.Max - openingBounds.V.Max > capSetback + tolerance))
            return null;

        var floor = -1;
        var outerSides = new HashSet<int>();
        var innerSides = new HashSet<int>();
        var walls = new Dictionary<BrepEdgeId, PocketChamferSide>();
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (i == cap)
                continue;
            if (ReadPocketQuad(_faces[i].Loops[0], origin, tolerance) is not { } ring)
                return null;
            if (IsPocketRectangle(ring, openingBounds, floorLevel, coordinates))
            {
                if (floor >= 0)
                    return null;
                floor = i;
                continue;
            }
            var boxSide = ReadPocketVerticalSide(ring, exteriorBounds, bottom, coordinates);
            if (IsPocketRectangle(ring, exteriorBounds, bottom, coordinates) || boxSide >= 0)
            {
                if (!outerSides.Add(boxSide))
                    return null;
                continue;
            }
            var pocketSide = ReadPocketVerticalSide(ring, openingBounds, floorLevel, coordinates);
            if (pocketSide < 0 || !innerSides.Add(pocketSide) || _faces[i].MassAttribute is not null)
                return null;
            var rims = ring.Edges.Where(pickedSet.Contains).ToArray();
            var lower = ring.Edges.Where(IsFloorRail).ToArray();
            if (rims is not [var rim] || lower is not [var rail])
                return null;
            var outward = pocketSide switch
            {
                0 => frame.XAxis.Scale(-1),
                1 => frame.XAxis,
                2 => frame.YAxis.Scale(-1),
                _ => frame.YAxis,
            };
            walls.Add(rim, new(new(i), rail, outward));
        }

        if (floor < 0 || outerSides.Count != 5 || walls.Count != 4)
            return null;
        var ordered = new PocketChamferSide[4];
        for (var i = 0; i < ordered.Length; i++)
        {
            if (!walls.TryGetValue(picked[i], out var side) ||
                !SeparatesPocketFaces(picked[i], new(cap), side.Face) ||
                !SeparatesPocketFaces(side.FloorRail, new(floor), side.Face))
                return null;
            ordered[i] = side;
        }
        return new(frame, new(cap), opening, openingBounds, ordered, -floorLevel);

        bool IsFloorRail(BrepEdgeId id)
        {
            var edge = GetEdge(id);
            return coordinates[edge.StartVertex!.Value.Index].Z == floorLevel &&
                coordinates[edge.EndVertex!.Value.Index].Z == floorLevel;
        }
    }

    private PocketQuad? ReadPocketQuad(BrepLoopId id, Point3d origin, double tolerance)
    {
        var loop = GetLoop(id);
        if (loop is not { Vertex: null, TrimCount: 4 } || loop.Edges.Length != 4)
            return null;
        var edgeIds = new HashSet<BrepEdgeId>();
        var corners = new HashSet<BrepVertexId>();
        foreach (var use in loop.Edges)
        {
            if (!edgeIds.Add(use.Edge) || !TryReadCrossingEndLine(GetEdge(use.Edge), origin, tolerance, out var segment))
                return null;
            corners.Add(segment.StartVertex);
            corners.Add(segment.EndVertex);
        }
        return corners.Count == 4 ? new PocketQuad(id, edgeIds.ToArray(), corners.ToArray()) : null;
    }

    private static Bounds2d PocketBounds(BrepVertexId[] corners, Point3d[] coordinates)
    {
        var bounds = Bounds2d.Empty;
        foreach (var corner in corners)
        {
            var point = coordinates[corner.Index];
            bounds = bounds.Include(new Point2d(point.X, point.Y));
        }
        return bounds;
    }

    private static bool IsPocketRectangle(PocketQuad ring, Bounds2d bounds, double level, Point3d[] coordinates)
    {
        var points = Array.ConvertAll(ring.Vertices, id => coordinates[id.Index]);
        return bounds.Width > 0 && bounds.Height > 0 && points.Distinct().Count() == 4 &&
            points.All(p => p.Z == level && IsPocketIntervalEnd(p.X, bounds.U) && IsPocketIntervalEnd(p.Y, bounds.V));
    }

    private static int ReadPocketVerticalSide(PocketQuad ring, Bounds2d bounds, double bottom, Point3d[] coordinates)
    {
        var points = Array.ConvertAll(ring.Vertices, id => coordinates[id.Index]);
        if (points.Distinct().Count() != 4 || !points.All(p =>
                (p.Z == 0 || p.Z == bottom) && IsPocketIntervalEnd(p.X, bounds.U) && IsPocketIntervalEnd(p.Y, bounds.V)))
            return -1;
        if (points.All(p => p.X == bounds.U.Min))
            return 0;
        if (points.All(p => p.X == bounds.U.Max))
            return 1;
        if (points.All(p => p.Y == bounds.V.Min))
            return 2;
        return points.All(p => p.Y == bounds.V.Max) ? 3 : -1;
    }

    private static bool IsPocketIntervalEnd(double coordinate, ParameterInterval interval) =>
        coordinate == interval.Min || coordinate == interval.Max;

    private bool SeparatesPocketFaces(BrepEdgeId id, BrepFaceId a, BrepFaceId b) =>
        GetRadialEdgeUses(id) is [var first, var second] &&
        ((first.Face == a && second.Face == b) || (first.Face == b && second.Face == a));

    private bool IsPocketRimOrMeridian(RectangularPocket pocket, BrepVertexId start, BrepVertexId end,
        BrepEdgeId id, double setback)
    {
        if (pocket.Opening.Edges.Contains(id))
            return true;
        var a = pocket.Frame.ToLocal(GetVertex(start).Point);
        var b = pocket.Frame.ToLocal(GetVertex(end).Point);
        return a.X == b.X && a.Y == b.Y && ((a.Z == -setback && b.Z == 0) || (a.Z == 0 && b.Z == -setback));
    }

    private static bool TryRewritePocketEdge(BrepEdge source, Point3d start, Point3d end, out BrepEdge rebuilt)
    {
        rebuilt = default;
        if (start == end || !start.IsFinite || !end.IsFinite)
            return false;
        var clock = source.Interval;
        var chord = new LineSegment3d(start, end);
        if (source.IsNativeBareLine != true)
        {
            rebuilt = source with { Curve = BrepPrimitives.RingIsoTrim(start, end, clock) };
            return true;
        }

        // Preserve the authored interval and a re-expressed unit-clock line carrier,
        // including the native meridians which use only a subinterval of that carrier.
        var velocity = end.OffsetFrom(start).Divide(clock.Length);
        var zero = start.Along(velocity, -clock.Min);
        var one = start.Along(velocity, 1 - clock.Min);
        if (!zero.IsFinite || !one.IsFinite || zero == one)
            return false;
        var basis = new LineSegment3d(zero, one);
        rebuilt = (source with { Curve = chord.ToBSplineCurve().Reparameterize(clock) }).WithNativeCarrier(true, basis);
        return true;
    }

    private BrepLoop RewritePocketLoop(BrepLoopId loopId, BrepEdge[] edges, BrepVertex[] vertices, AffineSurfaceChart chart) =>
        RewritePocketLoop(GetLoop(loopId), edges, vertices, chart);

    private static BrepLoop RewritePocketLoop(BrepLoop original, BrepEdge[] edges, BrepVertex[] vertices,
        AffineSurfaceChart chart, BrepEdgeId? heldEdge = null)
    {
        var trims = new BrepTrim[original.TrimCount];
        for (var i = 0; i < trims.Length; i++)
        {
            var old = original.GetTrim(i);
            if (heldEdge.HasValue && old.Edge == heldEdge)
            {
                trims[i] = old;
                continue;
            }
            var edge = edges[old.Edge!.Value.Index];
            var start = chart.ParametersOf(vertices[edge.StartVertex!.Value.Index].Point);
            var end = chart.ParametersOf(vertices[edge.EndVertex!.Value.Index].Point);
            trims[i] = old with { ParameterCurve = BrepPrimitives.RingIsoTrim(new(start.X, start.Y, 0),
                new(end.X, end.Y, 0), edge.Interval) };
        }
        return new(trims, vertex: null);
    }

    private sealed record RectangularPocket(Frame3d Frame, BrepFaceId Cap, PocketQuad Opening, Bounds2d OpeningBounds,
        PocketChamferSide[] Sides, double Depth);

    private readonly record struct PocketQuad(BrepLoopId Id, BrepEdgeId[] Edges, BrepVertexId[] Vertices);

    private readonly record struct PocketChamferSide(BrepFaceId Face, BrepEdgeId FloorRail, Vector3d Outward);
}
