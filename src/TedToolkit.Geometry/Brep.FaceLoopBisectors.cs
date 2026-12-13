// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts query/face/p3.rs::find_and_classify_loop_bisector_cached and the cyclic start in
// query/face/p4.rs::classify_loops_cached for transverse encounters of affine UV trims.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct LoopBisectorTrim(BrepEdge Edge, Point2d Start, Point2d End);

    private bool CheckCyclicBandBisector(BrepFace face, int area, List<PeriodicLoopBoundary> winding,
        double resolution, CancellationToken cancellationToken)
    {
        // This path reads the area-loop passes after the initial seam walk has marked the winding loops.
        if (winding.Any(boundary => boundary.Index >= area || !boundary.SeamStation.HasValue) ||
            face.Loops.Length != winding.Count + 1)
            return true;

        var support = face.Surface;
        var domain = support.ActiveSurfaceBounds;
        if (domain != face.NurbsForm.ActiveSurfaceBounds)
            return true;
        var trims = new LoopBisectorTrim[face.Loops.Length][];
        for (var i = 0; i < trims.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var loop = GetLoop(face.Loops[i]);
            trims[i] = new LoopBisectorTrim[loop.TrimCount];
            var visited = new HashSet<BrepEdgeId>();
            for (var j = 0; j < loop.TrimCount; j++)
            {
                var trim = ReadDirectedLoopTrim(loop, j, face.FirstSideIsReversed);
                var curve = trim.ParameterCurve;
                if (trim.Edge is not { } edge || !visited.Add(edge) ||
                    BrepCurveGeometry.ReadExactAffineSpline(curve, new(curve.DomainStart, curve.DomainEnd)) is not
                        { Degree: 1, ControlPoints.Length: 2 })
                    return true;
                var start = EvaluateParameterTrim(trim, 0);
                var end = EvaluateParameterTrim(trim, 1);
                if (!domain.Contains(start, resolution) || !domain.Contains(end, resolution) || start == end)
                    return true;
                // The first seam curve misses the area loop. No affine boundary trim lies
                // along either seam, so the face has no complete seam bounding the UV walk.
                if (i == area ? !domain.Contains(start, -resolution) || !domain.Contains(end, -resolution) :
                    start.X == end.X && !domain.U.Contains(start.X, -resolution) ||
                    start.Y == end.Y && !domain.V.Contains(start.Y, -resolution))
                    return true;
                trims[i][j] = new(GetEdge(edge), start, end);
            }
        }

        foreach (var trim in trims[area])
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = trim.Edge;
            var midpoint = edge.Curve.Evaluate(edge.Interval.Midpoint);
            var start = edge.Curve.Evaluate(edge.Interval.Min);
            var end = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
            if (Math.Min(midpoint.OffsetFrom(start).Length, midpoint.OffsetFrom(end).Length) < 10 * edge.Tolerance)
                continue;
            var seed = new Point2d(double.Lerp(trim.Start.X, trim.End.X, .5), double.Lerp(trim.Start.Y, trim.End.Y, .5));
            if (!support.TryDropPoint(midpoint, out var drop, domain, preferredParameters: seed))
                continue;

            // Retain the marked winding boundaries as well as the target area loop.
            // Doubly periodic supports try the full U isoline first, then the full V isoline.
            if (ReadAtIsoline(alongU: true, drop.Parameters.Y) is { } u)
                return u;
            if (ReadAtIsoline(alongU: false, drop.Parameters.X) is { } v)
                return v;
        }
        return true;

        bool? ReadAtIsoline(bool alongU, double station)
        {
            var crossedArea = false;
            var entering = false;
            for (var index = 0; index < trims.Length; index++)
                foreach (var trim in trims[index])
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var from = (alongU ? trim.Start.Y : trim.Start.X) - station;
                    var to = (alongU ? trim.End.Y : trim.End.X) - station;
                    if (Math.Abs(from) <= resolution || Math.Abs(to) <= resolution)
                        return null;
                    if (Math.Sign(from) == Math.Sign(to))
                        continue;

                    var fraction = from / (from - to);
                    var u = alongU ? double.Lerp(trim.Start.X, trim.End.X, fraction) : station;
                    var v = alongU ? station : double.Lerp(trim.Start.Y, trim.End.Y, fraction);
                    var point = support.Evaluate(u, v);
                    if (IsAtVertex(trim.Edge.StartVertex) || IsAtVertex(trim.Edge.EndVertex))
                        return null;

                    if (index == area)
                        crossedArea = true;
                    else
                        entering |= alongU ? from > to : from < to;

                    bool IsAtVertex(BrepVertexId? id)
                    {
                        if (id is not { } vertexId)
                            return false;
                        var vertex = GetVertex(vertexId);
                        var zone = Math.Max(face.Tolerance, Math.Max(trim.Edge.Tolerance, vertex.Tolerance));
                        return point.OffsetFrom(vertex.Point).Length <= zone;
                    }
                }
            return crossedArea ? entering : null;
        }
    }

    // Adapts the bounded nonperiodic walk in query/face/p4.rs::classify_loops_cached.
    private bool? ClassifyPlanarLoopBisectors(BrepFace face, PlanarSurface3d plane,
        out BrepFaceLoopClassification[] classifications, CancellationToken cancellationToken)
    {
        classifications = [];
        var ids = face.Loops;
        var domain = face.NurbsForm.ActiveSurfaceBounds;
        var resolution = FaceUvRegion.ReadResolution(domain);
        var prepared = new PlanarBisectorTrim[ids.Length][];
        var marked = new bool[ids.Length];
        var roles = new BrepFaceLoopRole?[ids.Length];
        var orientations = new BrepLoopOrientation[ids.Length];
        var parents = new BrepLoopId?[ids.Length];

        try
        {
            for (var i = 0; i < ids.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var loop = GetLoop(ids[i]);
                var trims = new PlanarBisectorTrim[loop.TrimCount];
                prepared[i] = trims;
                if (loop.Vertex.HasValue)
                {
                    roles[i] = BrepFaceLoopRole.Point;
                    continue;
                }

                // Only fully represented closed loops reach the transverse classification.
                if (trims.Length == 0 ||
                    ReadLoopOrientation(loop, resolution, cancellationToken, requireConnected: true, out _) ==
                    BrepLoopOrientation.Undetermined)
                    return null;

                for (var j = 0; j < trims.Length; j++)
                {
                    var trim = ReadDirectedLoopTrim(loop, j, face.FirstSideIsReversed);
                    if (trim is not { Edge: { } id, ParameterCurve: { } curve })
                        return null;
                    var edge = GetEdge(id);
                    if (!edge.Interval.HasSameBounds(curve.DomainStart, curve.DomainEnd))
                        return null;
                    var spline = BSplineSurface.ProjectToUvPlane(
                        BrepCurveGeometry.ToBoundedSpline(curve, edge.Interval, resolution));
                    trims[j] = new(id, edge, spline, trim.IsReversed);
                }
            }

            var walked = false;
            for (var target = 0; target < ids.Length; target++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (marked[target] || roles[target] == BrepFaceLoopRole.Point)
                    continue;

                var touches = FindPlanarLoopBisector(face, plane, domain, prepared, prepared[target],
                    marked, roles, resolution, cancellationToken);
                if (touches is null)
                    return null;

                var counts = new int[ids.Length];
                foreach (var crossing in touches)
                    counts[crossing.Loop]++;
                if (counts[target] == 0 || counts[target] % 2 != 0)
                    return false;
                for (var next = target; next < ids.Length; next++)
                    if (counts[next] > 0 && counts[next] % 2 == 0)
                        marked[next] = true;

                // Each bisector replaces the tree. Containment and orientation remain attached
                // to the first entry, even when a later bisector excludes a marked inner loop.
                Array.Clear(parents);
                var seen = new bool[ids.Length];
                var stack = new Stack<int>();
                foreach (var crossing in touches)
                {
                    if (stack.TryPeek(out var top) && top == crossing.Loop)
                    {
                        stack.Pop();
                        continue;
                    }

                    var index = crossing.Loop;
                    roles[index] ??= stack.Count switch
                    {
                        0 => BrepFaceLoopRole.Outer,
                        1 => BrepFaceLoopRole.Inner,
                        var depth when depth % 2 == 0 => BrepFaceLoopRole.NestedEven,
                        _ => BrepFaceLoopRole.NestedOdd,
                    };
                    if (orientations[index] == BrepLoopOrientation.Undetermined)
                        orientations[index] = crossing.ArrivesFromRight
                            ? BrepLoopOrientation.Counterclockwise : BrepLoopOrientation.Clockwise;
                    if (!seen[index])
                    {
                        seen[index] = true;
                        parents[index] = stack.TryPeek(out top) ? ids[top] : null;
                    }
                    stack.Push(index);
                }
                walked = true;
            }

            if (!walked || roles.Any(role => !role.HasValue))
                return false;
            var result = new BrepFaceLoopClassification[ids.Length];
            for (var i = 0; i < result.Length; i++)
                result[i] = new(ids[i], roles[i]!.Value, orientations[i], parents[i]);
            classifications = result;
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private readonly record struct PlanarBisectorTrim(BrepEdgeId Id, BrepEdge Edge, BSplineCurve Curve, bool Reversed);
    private readonly record struct PlanarBisectorCrossing(int Loop, double Parameter, bool ArrivesFromRight);

    // query/face/p3.rs::find_and_classify_loop_bisector_cached tries the held edge midpoint
    // and six angles around its spatial tangent projected to UV.
    private List<PlanarBisectorCrossing>? FindPlanarLoopBisector(BrepFace face, PlanarSurface3d plane, Bounds2d domain,
        PlanarBisectorTrim[][] loops, PlanarBisectorTrim[] target, bool[] marked, BrepFaceLoopRole?[] roles,
        double resolution, CancellationToken cancellationToken)
    {
        var longestLength = 0d;
        PlanarBisectorTrim? longest = null;
        for (var i = 0; i < target.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var trim = target[i];
            var edge = trim.Edge;
            var middle = edge.Curve.EvaluateJet(edge.Interval.Midpoint, SplineKnotSide.Right);
            var first = edge.Curve.Evaluate(edge.Interval.Min);
            var last = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
            var firstHalf = Math.Sqrt(middle.Position.OffsetFrom(first).LengthSquared);
            var lastHalf = Math.Sqrt(middle.Position.OffsetFrom(last).LengthSquared);
            var length = Math.Max(firstHalf, lastHalf);
            if (longest is null || longestLength < length)
            {
                longest = trim;
                longestLength = length;
            }
            if (target.Count(candidate => candidate.Id == trim.Id) % 2 == 0 ||
                firstHalf < 10 * edge.Tolerance || lastHalf < 10 * edge.Tolerance)
            {
                if (i + 1 < target.Length)
                    continue;
                // Native p3 retains the current edge midpoint and interval. The longest use
                // supplies only the UV seed when the last edge fails the culling tests.
                trim = longest!.Value;
            }

            var hint = ReadPlanarBisectorHint(trim.Curve, edge.Interval.Midpoint);
            if (!face.NurbsForm.TryDropPoint(middle.Position, out var drop, domain, preferredParameters: hint) ||
                SurfaceProjector.ProjectPlaneDisplacement(plane, middle.FirstDerivative) is not { } tangent)
                continue;

            var center = Math.Atan2(tangent.Y, tangent.X) * (180 / Math.PI);
            var range = new ParameterInterval(center - 90, center + 90);
            for (var trial = 0; trial < 6; trial++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var angle = range.Evaluate(trial / 5d);
                if (Math.Abs(angle - center) < 5)
                    angle += 5;
                var (sin, cos) = Math.SinCos(angle * (Math.PI / 180));
                var direction = new Vector2d(cos, sin);
                if (!TryClipPlanarBisector(domain, drop.Parameters, direction, out var bisector))
                    continue;
                var crossings = ReadTransversePlanarLoopCrossings(plane, face.Tolerance, drop.Parameters, direction,
                    bisector, loops, marked, roles, resolution, cancellationToken, out var coincidentStation);
                if (coincidentStation)
                    return null;
                if (crossings is not null)
                    return crossings;
            }
        }
        // The last dirty trial needs native vertex-sector and coincident edge classification.
        return null;
    }

    private static Point2d? ReadPlanarBisectorHint(BSplineCurve trim, double station)
    {
        // A longest-edge fallback can leave the current edge's station outside the chosen UV curve.
        // Native p3 ignores an unsuccessful UV guess and still projects the current spatial midpoint.
        if (station < trim.DomainStart || station > trim.DomainEnd)
            return null;
        try
        {
            var point = trim.Evaluate(station);
            return point.IsFinite ? new Point2d(point.X, point.Y) : null;
        }
        catch (ArithmeticException)
        {
            return null;
        }
    }

    private static bool TryClipPlanarBisector(Bounds2d domain, Point2d origin, Vector2d direction,
        out ParameterInterval interval)
    {
        const double zero = 1e-12;
        const double room = 100 * zero;
        var limits = ParameterInterval.Empty;
        AddBoundary(origin.X, origin.Y, direction.X, direction.Y, domain.U, domain.V);
        AddBoundary(origin.Y, origin.X, direction.Y, direction.X, domain.V, domain.U);
        interval = limits;
        return limits.Length > 0;

        void AddBoundary(double primary, double secondary, double along, double across,
            ParameterInterval station, ParameterInterval border)
        {
            if (Math.Abs(along) <= zero)
                return;
            foreach (var bound in new[] { station.Min, station.Max })
            {
                var parameter = (bound - primary) / along;
                if (border.Contains(secondary + parameter * across, room))
                    limits = limits.Include(parameter);
            }
        }
    }

    private List<PlanarBisectorCrossing>? ReadTransversePlanarLoopCrossings(PlanarSurface3d plane,
        double faceTolerance, Point2d origin, Vector2d direction, ParameterInterval interval,
        PlanarBisectorTrim[][] loops, bool[] marked, BrepFaceLoopRole?[] roles, double resolution,
        CancellationToken cancellationToken, out bool coincidentStation)
    {
        coincidentStation = false;
        var crossings = new List<PlanarBisectorCrossing>();
        var section = new Plane3d(new(origin.X, origin.Y, 0), new(-direction.Y, direction.X, 0));
        for (var i = 0; i < loops.Length; i++)
        {
            if (marked[i] && roles[i] != BrepFaceLoopRole.Outer)
                continue;
            foreach (var trim in loops[i])
            {
                cancellationToken.ThrowIfCancellationRequested();
                foreach (var hit in trim.Curve.IntersectPlane(section, coplanarTolerance: resolution))
                {
                    var uv = new Point2d(hit.Point.X, hit.Point.Y);
                    var station = uv.OffsetFrom(origin).Dot(direction);
                    if (!interval.Contains(station, resolution))
                        continue;
                    if (hit.IsRange)
                        return null;
                    var position = plane.Evaluate(uv.X, uv.Y);
                    if (AtVertex(trim.Edge.StartVertex) || AtVertex(trim.Edge.EndVertex))
                        return null;
                    var slope = trim.Curve.EvaluateJet(hit.Parameters.Min, hit.Side).FirstDerivative;
                    var cross = new Vector2d(slope.X, slope.Y).Cross(direction);
                    if (cross != 0)
                        crossings.Add(new(i, station, (cross > 0) != trim.Reversed));

                    bool AtVertex(BrepVertexId? id)
                    {
                        if (id is not { } vertexId)
                            return false;
                        var vertex = GetVertex(vertexId);
                        var zone = Math.Max(faceTolerance, Math.Max(trim.Edge.Tolerance, vertex.Tolerance));
                        return position.OffsetFrom(vertex.Point).Length <= zone;
                    }
                }
            }
        }
        crossings.Sort((a, b) => a.Parameter.CompareTo(b.Parameter));

        // A coincident station from different loops needs native point-classification precedence.
        for (var i = 1; i < crossings.Count; i++)
            if (crossings[i].Parameter - crossings[i - 1].Parameter <= resolution)
            {
                coincidentStation = true;
                return null;
            }
        return crossings;
    }
}
