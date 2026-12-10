// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Retains the window stock around the two installed section mitres in SolidCore #23151.

using WindowBand = TedToolkit.Geometry.ExactRoundBuilder.UprightWindowBand;
using WindowJoin = TedToolkit.Geometry.ExactRoundBuilder.UprightWindowJoin;
using WindowRim = TedToolkit.Geometry.ExactRoundBuilder.PreparedUprightWindowRim;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    // Full spatial rails on their publication clocks. Both sides of the subsequent
    // sew use these exact curves, with separate stock and rolling-form UV lifts.
    internal sealed record WindowAssemblyRails(BSplineCurve FirstCap, BSplineCurve FirstWall,
        BSplineCurve SecondCap, BSplineCurve SecondWall);

    internal sealed record WindowRetainedOpening(Brep Body, BrepEdgeId FirstCap, BrepEdgeId FirstWall,
        BrepEdgeId SecondCap, BrepEdgeId SecondWall, BrepEdgeId FirstUpright, BrepEdgeId SecondUpright,
        BrepVertexId FirstX, BrepVertexId SecondX, BrepVertexId FirstS, BrepVertexId SecondS, bool[] OutwardSenses);

    private readonly record struct WindowHeldUpright(BrepEdgeId Edge, BrepVertexId Corner,
        BrepVertexId Rear, BrepVertexId Station, ParameterInterval Retained);

    internal WindowRetainedOpening? TryPrepareWindowRetainedOpening(WindowRim rim, WindowAssemblyRails rails,
        double tolerance, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!(tolerance > 0 && double.IsFinite(tolerance)) || !IsManifoldSolid || GetMaterialCensus() != (1, 0) ||
            rim.First.Guide == rim.Second.Guide || rim.First.Wall == rim.Second.Wall || rim.A.Ruling == rim.B.Ruling ||
            rim.A.SourceCorner == rim.B.SourceCorner || rim.First.RearRim == rim.Second.RearRim)
            return null;
        try
        {
            return Prepare();
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }

        WindowRetainedOpening? Prepare()
        {
            var front = GetFace(rim.Front);
            var rear = GetFace(rim.Rear);
            if (rim.Front == rim.Rear || front.Loops is not [var outer, var hole] || hole != rim.Hole ||
                front.Plane is not { } plane || rear is not { Plane: not null, Loops.Length: 2 } ||
                GetLoop(hole).Edges is not [var left, var right] || GetLoop(hole).TrimCount != 2 ||
                (left.Edge == rim.First.Guide) == (right.Edge == rim.First.Guide) ||
                (left.Edge == rim.Second.Guide) == (right.Edge == rim.Second.Guide))
                return null;

            var vertices = new List<BrepVertex>(_vertices);
            var edges = new List<BrepEdge>(_edges);
            var loops = (BrepLoop[])_loops.Clone();
            var xA = AddVertex(rim.A.Mitre.Curve.Evaluate(rim.A.Mitre.Curve.DomainStart), tolerance);
            var xB = AddVertex(rim.B.Mitre.Curve.Evaluate(rim.B.Mitre.Curve.DomainStart), tolerance);
            var sA = AddVertex(rim.A.HeldWallPoint, tolerance);
            var sB = AddVertex(rim.B.HeldWallPoint, tolerance);
            if (ReadUpright(rim.A, sA) is not { } uprightA || ReadUpright(rim.B, sB) is not { } uprightB ||
                !TryBindRail(rails.FirstCap, xA, xB, rim.Front, rim.First.Guide, out var capA) ||
                !TryBindRail(rails.SecondCap, xA, xB, rim.Front, rim.Second.Guide, out var capB) ||
                !TryBindRail(rails.FirstWall, sA, sB, rim.First.Wall, rim.First.Guide, out var wallA) ||
                !TryBindRail(rails.SecondWall, sA, sB, rim.Second.Wall, rim.Second.Guide, out var wallB))
                return null;

            var capTrims = new BrepTrim[2];
            for (var i = 0; i < capTrims.Length; i++)
            {
                var source = GetLoop(hole).GetTrim(i);
                var id = source.Edge == rim.First.Guide ? capA : capB;
                var range = edges[id.Index].Interval;
                if (SurfaceParameterCurves.OnPlane(plane, edges[id.Index].Curve, range) is not ICurve3d uv ||
                    !TryReplaceFrontUse(source, id, uv, xA, xB, out capTrims[i]))
                    return null;
            }
            if (!IsWindowTrimCycle(capTrims, edges) || !CertifyWindowCapHole(rim, outer, capTrims, edges, tolerance, cancellationToken))
                return null;
            loops[hole.Index] = new(capTrims);

            if (!ReplaceWall(rim.First, wallA, uprightA, uprightB) || !ReplaceWall(rim.Second, wallB, uprightA, uprightB))
                return null;

            // The old slots of all held trims are unchanged, including both
            // clipped upright occurrences. Only the deleted guide cycles fall out.
            BrepEdgeUseReference[]?[]? radial = null;
            if (_authoredRadialUses is not null)
            {
                radial = new BrepEdgeUseReference[]?[edges.Count];
                _authoredRadialUses.CopyTo(radial, 0);
                radial[rim.First.Guide.Index] = null;
                radial[rim.Second.Guide.Index] = null;
            }
            var exterior = Enumerable.Range(0, _faces.Length).Select(i => ReadOutwardFaceUse(new(i))).ToArray();
            var draft = new Brep(vertices.ToArray(), edges.ToArray(), loops, _faces,
                [new(new(0), [.. exterior, .. exterior.Select(use => use with { IsReversed = !use.IsReversed })])],
                [new(true, [new(0)])], radial, tolerance: Tolerance);
            var keep = Enumerable.Repeat(true, _faces.Length).ToArray();
            var retained = BrepStitcher.KeepFaces(draft, keep, out var edgeMap, out var pointMap,
                keepRadialOrder: true, keepWires: false).ReanchorAuthoredRadialUses(cancellationToken);
            if (edgeMap.ContainsKey(rim.First.Guide) || edgeMap.ContainsKey(rim.Second.Guide) ||
                pointMap.ContainsKey(rim.A.SourceCorner) || pointMap.ContainsKey(rim.B.SourceCorner) ||
                retained.CheckTopology(cancellationToken).Length != 0 ||
                (retained.Faces.Length, retained.Edges.Length, retained.Vertices.Length) != (_faces.Length, _edges.Length + 2, _vertices.Length + 2))
                return null;

            var oldWitnessTrim = GetLoop(hole).GetTrim(0).ParameterCurve;
            var witness = oldWitnessTrim.Evaluate(new ParameterInterval(oldWitnessTrim.DomainStart, oldWitnessTrim.DomainEnd).Midpoint);
            if (retained.ClassifyLoopUv(rim.Front, retained.GetFace(rim.Front).Loops[1], new(witness.X, witness.Y), tolerance)
                .Location != BrepLoopUvLocation.Inside)
                return null;

            var openings = new[] { edgeMap[capA], edgeMap[capB], edgeMap[wallA], edgeMap[wallB] };
            var observed = Enumerable.Range(0, retained.Edges.Length).Select(i => new BrepEdgeId(i))
                .Where(id => retained.GetRadialEdgeUses(id).Length == 1).ToHashSet();
            if (!observed.SetEquals(openings))
                return null;
            foreach (var source in new[] { uprightA, uprightB })
                if (!retained.TryBoundEdgeTrimGap(edgeMap[source.Edge], ReadWindowStockZone(tolerance, GetEdge(source.Edge).Tolerance,
                        GetFace(rim.First.Wall).Tolerance, GetFace(rim.Second.Wall).Tolerance), out _, cancellationToken))
                    return null;
            foreach (var id in openings)
                if (!retained.TryBoundEdgeTrimGap(id, retained.GetEdge(id).Tolerance, out _, cancellationToken))
                    return null;

            return new(retained, openings[0], openings[2], openings[1], openings[3],
                edgeMap[uprightA.Edge], edgeMap[uprightB.Edge], pointMap[xA], pointMap[xB], pointMap[sA], pointMap[sB],
                Array.ConvertAll(exterior, use => use.IsReversed));

            BrepVertexId AddVertex(Point3d point, double zone)
            {
                if (!point.IsFinite)
                    throw new ArithmeticException("A window join vertex is nonfinite.");
                var id = new BrepVertexId(vertices.Count);
                vertices.Add(new(point) { Tolerance = zone });
                return id;
            }

            WindowHeldUpright? ReadUpright(WindowJoin join, BrepVertexId station)
            {
                var original = GetEdge(join.Ruling);
                if (!HasWindowRadialPair(join.Ruling, rim.First.Wall, rim.Second.Wall) ||
                    original.StartVertex is not { } a || original.EndVertex is not { } b || (a == join.SourceCorner) == (b == join.SourceCorner) ||
                    join.RulingParameter <= original.Interval.Min || join.RulingParameter >= original.Interval.Max ||
                    original.Curve.Evaluate(join.RulingParameter) != join.HeldWallPoint)
                    return null;

                // These are the rear children of ApplyBoundarySplits, in the original slots.
                // No front child is created because neither of its occurrences survives.
                var fromFront = a == join.SourceCorner;
                var range = fromFront ? new ParameterInterval(join.RulingParameter, original.Interval.Max)
                    : new(original.Interval.Min, join.RulingParameter);
                var remote = fromFront ? b : a;
                edges[join.Ruling.Index] = original with
                {
                    Interval = range,
                    StartVertex = fromFront ? station : remote,
                    EndVertex = fromFront ? remote : station,
                };
                return new(join.Ruling, join.SourceCorner, remote, station, range);
            }

            bool TryBindRail(BSplineCurve curve, BrepVertexId first, BrepVertexId last, BrepFaceId owner,
                BrepEdgeId oldGuide, out BrepEdgeId id)
            {
                id = default;
                var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
                if (!(range.Length > 0 && double.IsFinite(range.Length)) ||
                    !(curve.Weights.IsEmpty || curve.Weights.ToArray().All(w => w > 0 && double.IsFinite(w))))
                    return false;
                var budget = ReadWindowStockZone(tolerance, GetEdge(oldGuide).Tolerance, GetFace(owner).Tolerance);
                var start = curve.Evaluate(range.Min);
                var end = curve.Evaluate(range.Max, SplineKnotSide.Left);
                var ab = Meets(start, first) && Meets(end, last);
                var ba = Meets(start, last) && Meets(end, first);
                if (ab == ba)
                    return false;
                id = new(edges.Count);
                edges.Add(new(curve, range, ab ? first : last, ab ? last : first) { Tolerance = budget });
                return true;

                bool Meets(Point3d point, BrepVertexId vertex) =>
                    CurveGapQueries.TryBoundPointDistance(point, vertices[vertex.Index].Point, out var gap) && gap <= budget / 2;
            }

            bool ReplaceWall(WindowBand band, BrepEdgeId rail, WindowHeldUpright a, WindowHeldUpright b)
            {
                var owner = GetFace(band.Wall);
                if (owner.Loops is not [var loopId] || GetLoop(loopId) is not { TrimCount: 4 } loop ||
                    !HasWindowRadialPair(band.RearRim, band.Wall, rim.Rear) ||
                    !HasWindowRadialPair(band.Guide, band.Wall, rim.Front))
                    return false;
                var trims = new BrepTrim[4];
                var checkpoint = edges[rail.Index];
                var hasFront = false;
                var hasRear = false;
                (bool Present, Point2d Uv) first = (false, default), last = (false, default);
                var guideIndex = -1;
                for (var i = 0; i < trims.Length; i++)
                {
                    var trim = loop.GetTrim(i);
                    if (trim.Edge is not { } id)
                        return false;
                    if (id == band.Guide)
                    {
                        if (hasFront)
                            return false;
                        hasFront = true;
                        guideIndex = i;
                    }
                    else if (id == band.RearRim)
                    {
                        if (hasRear)
                            return false;
                        hasRear = true;
                        trims[i] = trim;
                    }
                    else
                    {
                        var held = id == a.Edge ? a : b;
                        var original = GetEdge(id);
                        if (id != held.Edge || !original.Interval.HasSameBounds(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd))
                            return false;
                        var basis = trim.ParameterCurve is BoundedUvCurve bounded ? bounded.Source : trim.ParameterCurve;
                        var window = new BoundedUvCurve(basis, held.Retained);
                        trims[i] = trim with { ParameterCurve = window };
                        var uv = window.Evaluate(held.Rear == original.EndVertex ? held.Retained.Min : held.Retained.Max);
                        if (held.Station == checkpoint.StartVertex)
                        {
                            if (first.Present)
                                return false;
                            first = (true, uv);
                        }
                        else
                        {
                            if (last.Present || held.Station != checkpoint.EndVertex)
                                return false;
                            last = (true, uv);
                        }
                    }
                }
                if (!hasFront || !hasRear || !first.Present || !last.Present ||
                    !TryReadExactWindowWallRail(owner, first.Uv, last.Uv, checkpoint.Interval, tolerance, cancellationToken, out var parameters) ||
                    !TryReplaceFrontUse(loop.GetTrim(guideIndex), rail, parameters, sA, sB, out trims[guideIndex]) ||
                    !IsWindowTrimCycle(trims, edges))
                    return false;
                loops[loopId.Index] = new(trims);
                return true;
            }

            bool TryReplaceFrontUse(BrepTrim original, BrepEdgeId replacement, ICurve3d uv,
                BrepVertexId newA, BrepVertexId newB, out BrepTrim trim)
            {
                trim = default;
                var former = GetEdge(original.Edge!.Value);
                var directed = original.IsReversed ? former.EndVertex : former.StartVertex;
                var tail = original.IsReversed ? former.StartVertex : former.EndVertex;
                if (directed == tail || directed != rim.A.SourceCorner && directed != rim.B.SourceCorner ||
                    tail != rim.A.SourceCorner && tail != rim.B.SourceCorner)
                    return false;
                var start = directed == rim.A.SourceCorner ? newA : newB;
                var spatial = edges[replacement.Index];
                if (spatial.StartVertex != start && spatial.EndVertex != start)
                    return false;
                trim = new(replacement, null, spatial.EndVertex == start, uv);
                return true;
            }
        }
    }

    private bool HasWindowRadialPair(BrepEdgeId id, BrepFaceId first, BrepFaceId second) =>
        GetRadialEdgeUses(id) is [var a, var b] && (a.Face == first && b.Face == second || a.Face == second && b.Face == first);

    private double ReadWindowStockZone(double tolerance, params double[] zones)
    {
        var result = Tolerance > 0 ? Math.Min(tolerance, Tolerance) : tolerance;
        foreach (var zone in zones)
            if (zone > 0)
                result = Math.Min(result, zone);
        return result;
    }

    private static bool IsWindowTrimCycle(BrepTrim[] trims, List<BrepEdge> edges)
    {
        BrepVertexId? first = null;
        BrepVertexId? previous = null;
        foreach (var trim in trims)
        {
            if (trim.Edge is not { } id)
                return false;
            var edge = edges[id.Index];
            var start = trim.IsReversed ? edge.EndVertex : edge.StartVertex;
            var end = trim.IsReversed ? edge.StartVertex : edge.EndVertex;
            if (!start.HasValue || !end.HasValue || (previous.HasValue && previous != start))
                return false;
            first ??= start;
            previous = end;
        }
        return first.HasValue && first == previous;
    }

    private static bool TryReadExactWindowWallRail(BrepFace wall, Point2d first, Point2d last, ParameterInterval clock,
        double tolerance, CancellationToken cancellationToken, out ICurve3d parameters)
    {
        parameters = null!;
        var domain = wall.ModeledDomain ?? wall.Surface.ActiveSurfaceBounds;
        // The original bounded walls are linear along U, with an unmodified
        // full V profile. Snap only the arithmetic discrepancy between the
        // two held upright UV sites to the same translation coordinate.
        if (wall.Surface.DegreeU != 1 || !domain.U.Contains(first.X) || !domain.U.Contains(last.X) ||
            first.Y == last.Y ||
            !(first.Y == domain.V.Min && last.Y == domain.V.Max || first.Y == domain.V.Max && last.Y == domain.V.Min))
            return false;
        var displacement = Math.Abs(first.X - last.X);
        if (displacement > 0)
        {
            var bound = new SurfaceDropBoundaryRepair(wall.NurbsForm, domain, cancellationToken);
            if (!bound.TryBoundPartials(new(Math.Min(first.X, last.X), Math.Max(first.X, last.X)),
                    new(domain.V.Min, domain.V.Max), out var rates) || ((RoundedInterval)displacement).TightMultiply(rates.X).High > tolerance / 64)
                return false;
        }
        parameters = new BSplineCurve2d(1, [new(first.X, first.Y), new(first.X, last.Y)],
            [clock.Min, clock.Min, clock.Max, clock.Max]);
        return true;
    }

    private bool CertifyWindowCapHole(WindowRim rim, BrepLoopId outer, BrepTrim[] hole, List<BrepEdge> edges,
        double tolerance, CancellationToken cancellationToken)
    {
        var front = GetFace(rim.Front);
        var changed = new BrepLoop(hole);
        var domain = front.ModeledDomain ?? front.Surface.ActiveSurfaceBounds;
        var precision = FaceUvRegion.ReadResolution(domain);
        var winding = GetFaceLoopUvOrientation(rim.Front, rim.Hole, cancellationToken);
        if (winding != BrepLoopOrientation.Clockwise || ReadLoopOrientation(changed, precision, cancellationToken) != winding)
            return false;

        var splines = new BSplineCurve[2];
        for (var i = 0; i < splines.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var range = edges[hole[i].Edge!.Value.Index].Interval;
            if (BrepCurveGeometry.ReadExactAffineSpline(hole[i].ParameterCurve, range) is not { } spline ||
                spline.ControlPoints.ToArray().Any(p => !domain.Contains(new(p.X, p.Y))) ||
                !WindowIntersectionClear(spline.IntersectSelf(precision)))
                return false;
            splines[i] = spline;
            var trace = new CurveOnSurface(front.Surface, spline, domain);
            var oldContacts = ClassifyFaceLoopCrossings(rim.Front, trace, cancellationToken);
            if (oldContacts.Any(contact => !contact.Touches.IsEmpty))
                return false;
            var point = spline.Evaluate(range.Midpoint);
            if (ClassifyLoopUv(rim.Front, outer, new(point.X, point.Y), tolerance).Location != BrepLoopUvLocation.Inside ||
                ClassifyLoopUv(rim.Front, rim.Hole, new(point.X, point.Y), tolerance).Location != BrepLoopUvLocation.Outside)
                return false;
        }

        var contacts = splines[0].IntersectCurve(splines[1], precision);
        if (contacts.LinearOverlaps.Length != 0 || contacts.CurvedOverlaps.Length != 0)
            return false;
        var edgeA = edges[hole[0].Edge!.Value.Index];
        var edgeB = edges[hole[1].Edge!.Value.Index];
        var sameDirection = edgeA.StartVertex == edgeB.StartVertex;
        foreach (var hit in contacts.Points)
        {
            if (!(IsEndpoint(splines[0], hit.FirstParameter, hit.FirstPoint, atStart: true) &&
                  IsEndpoint(splines[1], hit.SecondParameter, hit.SecondPoint, atStart: sameDirection)) &&
                !(IsEndpoint(splines[0], hit.FirstParameter, hit.FirstPoint, atStart: false) &&
                  IsEndpoint(splines[1], hit.SecondParameter, hit.SecondPoint, atStart: !sameDirection)))
                return false;
        }

        return true;

        bool IsEndpoint(BSplineCurve curve, double parameter, Point3d point, bool atStart)
        {
            var endpoint = atStart ? curve.DomainStart : curve.DomainEnd;
            var (site, tangent) = curve.EvaluateWithDerivative(endpoint, atStart ? SplineKnotSide.Right : SplineKnotSide.Left);
            var reach = 4 * precision;
            return point.OffsetFrom(site).Length <= reach &&
                Math.Abs(parameter - endpoint) * tangent.Length <= reach;
        }
    }

    private static bool WindowIntersectionClear(SplineCurveIntersections contacts) =>
        contacts.Points.Length == 0 && contacts.LinearOverlaps.Length == 0 && contacts.CurvedOverlaps.Length == 0;
}
