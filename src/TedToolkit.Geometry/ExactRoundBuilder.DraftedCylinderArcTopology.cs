// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the selected circular band and end insertion in blend/fillet_exact.rs and blend/fillet_executive.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed record DraftedCylinderArcRib(BSplineCurve Curve, BSplineCurve OnRound, BSplineCurve OnFlat,
        double CapStation, double WallStation, Point3d CapPoint, Point3d WallPoint);

    internal static bool TryInsertSelectedDraftedCylinderArcRound(Brep stock, BrepEdgeRound selection, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? result, out BrepFaceId[] roundFaces)
    {
        result = null;
        roundFaces = [];
        try
        {
            if (!TryPrepareDraftedCylinderArcFit(stock, selection.Edge, selection.Radius, tolerance, token, out var fit))
                return false;
            if (fit.First.Wall != fit.Last.Wall)
                return TryAssembleMergedDraftedCylinderArc(stock, fit, tolerance, token, out result, out roundFaces);
            if (!TryReadDraftedArcLowerRimBreaks(stock, fit, tolerance, token, out var prepared) ||
                !TryAssembleDraftedCylinderArc(prepared, fit, tolerance, token, out result))
                return false;
            roundFaces = [new(stock.Faces.Length), new(stock.Faces.Length + 1)];
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryReadDraftedArcLowerRimBreaks(Brep stock, DraftedCylinderArcFit fit, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? result)
    {
        result = null;
        if (stock.Faces.Length != 4 || fit.Form.Label is not TorusFaceLabel round)
            return false;
        var wall = fit.First.Wall;
        var lower = Enumerable.Range(0, stock.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => id != fit.Cap && id != fit.Flat && id != wall);
        var face = stock.GetFace(lower);
        if (!AffineSurfaceChart.TryCreate(face.Surface, out var chart) ||
            chart.Frame.ZAxis.Cross(round.Frame.ZAxis).Length > AngularRoundoff)
            return false;

        var axis = round.Frame.ZAxis;
        var axial = chart.Frame.Origin.OffsetFrom(round.Frame.Origin).Dot(axis);
        if (!(axial < -tolerance))
            return false;
        var lowerCenter = round.Frame.Origin.Along(axis, axial);
        var ring = new Circle3d(round.Frame.Translate(lowerCenter.OffsetFrom(round.Frame.Origin)), round.MajorRadius + round.MinorRadius);
        var rims = stock.GetFaceEdgeIds(lower, outerLoopOnly: true);
        if (rims.Length is not (1 or 3))
            return false;
        var lowerAtA = Project(fit.First.Corner);
        var lowerAtB = Project(fit.Last.Corner);
        var certified = new HashSet<BrepVertexId>();
        foreach (var id in rims)
        {
            token.ThrowIfCancellationRequested();
            var edge = stock.GetEdge(id);
            var uses = stock.GetRadialEdgeUses(id);
            if (uses is not [var a, var b] || !((a.Face == wall && b.Face == lower) || (a.Face == lower && b.Face == wall)) ||
                edge is not { StartVertex: { } start, EndVertex: { } end } ||
                ConicSectionForm.FromSpline(ring, BrepCurveGeometry.ToBoundedSpline(edge, 0)) is not { Angles.Length: > 0 })
                return false;
            certified.Add(start);
            certified.Add(end);
        }

        // Native retains two lower-circle breaks at the axial projections of the original chord ends.
        if (rims.Length == 3)
        {
            if (certified.Count != 3 || !Contains(lowerAtA) || !Contains(lowerAtB))
                return false;
            return PrepareLowerRims(stock, rims, out result);
        }
        var rim = rims[0];
        var carrier = stock.GetEdge(rim);
        if (carrier.StartVertex != carrier.EndVertex || carrier.MassAttribute is not null ||
            stock.ClosestPointOnEdge(rim, lowerAtA, tolerance / 8) is not { EdgeParameter: { } first, Distance: var gapA } ||
            stock.ClosestPointOnEdge(rim, lowerAtB, tolerance / 8) is not { EdgeParameter: { } last, Distance: var gapB } ||
            !(gapA <= tolerance / 8 && gapB <= tolerance / 8 &&
                carrier.Interval.Min < Math.Min(first, last) && Math.Max(first, last) < carrier.Interval.Max && first != last))
            return false;
        if (first > last)
            (first, last) = (last, first);
        var firstVertex = new BrepVertexId(stock.Vertices.Length);
        var lastVertex = new BrepVertexId(stock.Vertices.Length + 1);
        BrepVertex[] vertices = [.. stock.Vertices, new(carrier.Curve.Evaluate(first)), new(carrier.Curve.Evaluate(last))];
        var (split, pieces) = stock.ApplyBoundarySplits(vertices, new() { [rim] = [(first, firstVertex), (last, lastVertex)] },
            token, preserveMatchedTrimParameters: true);
        var prepared = split.MatchSewnTrimIntervals(pieces[rim].ToHashSet(), token, makePortable: true);
        return PrepareLowerRims(prepared, pieces[rim], out result);

        Point3d Project(BrepVertexId id)
        {
            var point = stock.GetVertex(id).Point;
            return point.Along(axis, lowerCenter.OffsetFrom(point).Dot(axis));
        }

        bool PrepareLowerRims(Brep owner, BrepEdgeId[] ids, [NotNullWhen(true)] out Brep? finished)
        {
            finished = null;
            BrepLoop[]? loops = null;
            foreach (var id in ids)
            {
                var uses = owner.GetRadialEdgeUses(id);
                if (uses is not [var a, var b] ||
                    !((a.Face == wall && b.Face == lower) || (a.Face == lower && b.Face == wall)))
                    return false;
                if (TryCertifyDraftedArcTrims(owner, id, tolerance, token))
                    continue;

                var edge = owner.GetEdge(id);
                var capUse = a.Face == lower ? a : b;
                var wallUse = a.Face == wall ? a : b;
                if (BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } spatial ||
                    !TryCertifyDraftedArcTrim(owner, id, edge, spatial, wallUse, tolerance, token))
                    return false;
                var capFace = owner.GetFace(lower);
                var loopId = capFace.Loops[capUse.LoopIndex];
                var loop = loops?[loopId.Index] ?? owner.GetLoop(loopId);
                var original = loop.GetTrim(capUse.TrimIndex);
                if (original.Edge != id || original.IsReversed != capUse.IsUpper ||
                    !edge.Interval.HasSameBounds(original.ParameterCurve.DomainStart, original.ParameterCurve.DomainEnd) ||
                    !TryProjectStraightCliffTrim(spatial, chart, tolerance / 8, out var onCap) ||
                    BrepCurveGeometry.ReadExactAffineSpline(onCap, edge.Interval) is not { } parameters ||
                    !TryProveDraftedArcAffineTrim(capFace, parameters, spatial, tolerance))
                    return false;
                var trims = new BrepTrim[loop.TrimCount];
                for (var i = 0; i < trims.Length; i++)
                    trims[i] = loop.GetTrim(i);
                trims[capUse.TrimIndex] = original with
                {
                    ParameterCurve = original.ParameterCurve is BoundedUvCurve ? new BoundedUvCurve(onCap, edge.Interval) : onCap,
                };
                loops ??= owner.Loops.ToArray();
                loops[loopId.Index] = new(trims, loop.Vertex);
            }
            if (loops is not null)
            {
                var radial = new BrepEdgeUseReference[]?[owner.Edges.Length];
                for (var i = 0; i < radial.Length; i++)
                    radial[i] = owner.GetAuthoredRadialUses(i);
                owner = new Brep(owner.Vertices.ToArray(), owner.Edges.ToArray(), loops, owner.Faces.ToArray(),
                    owner.Shells.ToArray(), owner.Regions.ToArray(), radial, tolerance: owner.Tolerance);
                foreach (var id in ids)
                    if (!TryCertifyDraftedArcTrims(owner, id, tolerance, token))
                        return false;
            }
            finished = owner;
            return true;
        }

        bool Contains(Point3d point) => certified.Any(id => Near(stock.GetVertex(id).Point, point, tolerance / 8));
    }

    private static bool TryAssembleDraftedCylinderArc(Brep source, DraftedCylinderArcFit fit, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? result)
    {
        result = null;
        var surface = fit.Form.Spline;
        var domain = fit.Form.ModeledDomain;
        var originalCap = source.GetFace(fit.Cap);
        if (fit.Form.Label is not TorusFaceLabel ring ||
            !AffineSurfaceChart.TryCreate(originalCap.Surface, out var capChart))
            return false;
        var first = ReadRib(fit.FirstRib);
        var last = ReadRib(fit.LastRib);
        var atSeam = source.GetVertex(fit.SeamVertex).Point;
        var radial = atSeam.OffsetFrom(ring.Frame.Origin).Cross(ring.Frame.ZAxis);
        if (!ring.Frame.ZAxis.Cross(radial).TryNormalizeDirection(out var direction))
            return false;
        var capJoin = ring.Frame.Origin.Along(ring.Frame.ZAxis, ring.MinorRadius).Along(direction, ring.MajorRadius);
        var wallJoin = ring.Frame.Origin.Along(direction, ring.MajorRadius + ring.MinorRadius);
        if (!TryReadJoinClock(domain.V.Min, wallJoin, out var seamClock) ||
            !(first.CapStation < seamClock && seamClock < last.CapStation &&
              first.WallStation < seamClock && seamClock < last.WallStation))
            return false;
        var seamSection = surface.CreateIsoCurveAtU(seamClock);
        if (!Near(seamSection.Evaluate(domain.V.Max, SplineKnotSide.Left), capJoin, tolerance / 16) ||
            !Near(seamSection.Evaluate(domain.V.Min), wallJoin, tolerance / 16))
            return false;

        var old = source.Edges.Length;
        BrepEdgeId firstWall = new(old), lastWall = new(old + 1), firstRib = new(old + 2), lastRib = new(old + 3);
        var seamRib = new BrepEdgeId(old + 4);
        var vertex = source.Vertices.Length;
        BrepVertexId firstFoot = new(vertex), jointFoot = new(vertex + 1), lastFoot = new(vertex + 2);
        var vertices = new BrepVertex[vertex + 3];
        source.Vertices.CopyTo(vertices);
        vertices[fit.First.Corner.Index] = new(first.CapPoint);
        vertices[fit.Last.Corner.Index] = new(last.CapPoint);
        vertices[fit.SeamVertex.Index] = new(capJoin);
        vertices[firstFoot.Index] = new(first.WallPoint);
        vertices[jointFoot.Index] = new(wallJoin);
        vertices[lastFoot.Index] = new(last.WallPoint);

        var edges = new BrepEdge[old + 5];
        source.Edges.CopyTo(edges);
        var firstCapRange = new ParameterInterval(first.CapStation, seamClock);
        var lastCapRange = new ParameterInterval(seamClock, last.CapStation);
        var firstWallRange = new ParameterInterval(first.WallStation, seamClock);
        var lastWallRange = new ParameterInterval(seamClock, last.WallStation);
        edges[fit.First.Rim.Index] = ArcEdge(domain.V.Max, firstCapRange, fit.First.Corner, fit.SeamVertex);
        edges[fit.Last.Rim.Index] = ArcEdge(domain.V.Max, lastCapRange, fit.SeamVertex, fit.Last.Corner);
        edges[firstWall.Index] = ArcEdge(domain.V.Min, firstWallRange, firstFoot, jointFoot);
        edges[lastWall.Index] = ArcEdge(domain.V.Min, lastWallRange, jointFoot, lastFoot);
        edges[firstRib.Index] = new(first.Curve, new(first.Curve.DomainStart, first.Curve.DomainEnd), fit.First.Corner, firstFoot);
        edges[lastRib.Index] = new(last.Curve, new(last.Curve.DomainStart, last.Curve.DomainEnd), fit.Last.Corner, lastFoot);
        edges[seamRib.Index] = new(seamSection, domain.V, jointFoot, fit.SeamVertex);
        var clipped = new Dictionary<BrepEdgeId, BrepEdge>(4);
        if (!Clip(fit.Chord, fit.First.Corner, fit.First.Corner) || !Clip(fit.Chord, fit.Last.Corner, fit.Last.Corner) ||
            !Clip(fit.First.Ellipse, fit.First.Corner, firstFoot) || !Clip(fit.Last.Ellipse, fit.Last.Corner, lastFoot) ||
            !Clip(fit.Seam, fit.SeamVertex, jointFoot))
            return false;
        foreach (var (id, edge) in clipped)
            edges[id.Index] = edge;

        var materialShell = source.Shells[source.GetRegion(source.Shells[0].Region).IsVoid ? 1 : 0];
        var capUse = materialShell.Faces.ToArray().Single(use => use.Face == fit.Cap);
        var firstCap = (BSplineCurve)edges[fit.First.Rim.Index].Curve;
        var lastCap = (BSplineCurve)edges[fit.Last.Rim.Index].Curve;
        if (!TryReadPlanarRoundFace(source, capUse, tolerance, out var planarCap) ||
            !FitsOpenCircularPlanarRail(source, planarCap, fit.First.Rim, fit.Chord, fit.Chord, firstCap, tolerance) ||
            !FitsOpenCircularPlanarRail(source, planarCap, fit.Last.Rim, fit.Chord, fit.Chord, lastCap, tolerance) ||
            !TryProjectMergedDraftArcCap(originalCap, capChart, firstCap, tolerance / 8, out var capWithFirstRail, out var firstOnCap) ||
            !AffineSurfaceChart.TryCreate(capWithFirstRail.Surface, out var firstCapChart) ||
            !TryProjectMergedDraftArcCap(capWithFirstRail, firstCapChart, lastCap, tolerance / 8, out var roundedCap, out var lastOnCap) ||
            !TryReadWallRail(fit.First, firstWall, out var firstOnWall) ||
            !TryReadWallRail(fit.Last, lastWall, out var lastOnWall))
            return false;

        if (!ReferenceEquals(capWithFirstRail, roundedCap))
        {
            if (!AffineSurfaceChart.TryCreate(roundedCap.Surface, out var extendedCapChart) ||
                !TryProjectStraightCliffTrim(firstCap, extendedCapChart, tolerance / 8, out var finalFirstTrim))
                return false;
            firstOnCap = finalFirstTrim;
        }

        var loops = new BrepLoop[source.Loops.Length + 2];
        source.Loops.CopyTo(loops);
        var capLoop = source.GetFace(fit.Cap).Loops[0];
        var flatLoop = source.GetFace(fit.Flat).Loops[0];
        var wallLoop = source.GetFace(fit.First.Wall).Loops[0];
        var roundLoopA = new BrepLoopId(source.Loops.Length);
        var roundLoopB = new BrepLoopId(source.Loops.Length + 1);
        if (!Rewrite(fit.Cap, capLoop) || !Rewrite(fit.Flat, flatLoop) || !Rewrite(fit.First.Wall, wallLoop))
            return false;

        var seamUv = new BSplineCurve(1, [new(seamClock, domain.V.Min, 0), new(seamClock, domain.V.Max, 0)],
            [domain.V.Min, domain.V.Min, domain.V.Max, domain.V.Max]);
        loops[roundLoopA.Index] = new(new BrepEdgeUse[]
        {
            new(firstRib, false, first.OnRound),
            new(firstWall, false, IsoTrim(firstWallRange, domain.V.Min)),
            new(seamRib, false, seamUv),
            new(fit.First.Rim, true, IsoTrim(firstCapRange, domain.V.Max)),
        });
        loops[roundLoopB.Index] = new(new BrepEdgeUse[]
        {
            new(seamRib, true, seamUv),
            new(lastWall, false, IsoTrim(lastWallRange, domain.V.Min)),
            new(lastRib, true, last.OnRound),
            new(fit.Last.Rim, true, IsoTrim(lastCapRange, domain.V.Max)),
        });

        var faceA = new BrepFaceId(source.Faces.Length);
        var faceB = new BrepFaceId(source.Faces.Length + 1);
        var shells = source.Shells.ToArray();
        bool? material = null;
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = shells[i];
            var reverse = Direction(shell, fit.Cap, capLoop, fit.First.Rim) == OnRound(roundLoopA, fit.First.Rim);
            if (Direction(shell, fit.Cap, capLoop, fit.Last.Rim) == (reverse ^ OnRound(roundLoopB, fit.Last.Rim)) ||
                Direction(shell, fit.First.Wall, wallLoop, firstWall) == (reverse ^ OnRound(roundLoopA, firstWall)) ||
                Direction(shell, fit.Last.Wall, wallLoop, lastWall) == (reverse ^ OnRound(roundLoopB, lastWall)) ||
                Direction(shell, fit.Flat, flatLoop, firstRib) == (reverse ^ OnRound(roundLoopA, firstRib)) ||
                Direction(shell, fit.Flat, flatLoop, lastRib) == (reverse ^ OnRound(roundLoopB, lastRib)))
                return false;
            if (!source.GetRegion(shell.Region).IsVoid)
                material = reverse;
            shells[i] = new(shell.Region, [.. shell.Faces, new BrepFaceUse(faceA, reverse), new BrepFaceUse(faceB, reverse)]);
        }
        if (material is not { } orientation)
            return false;

        var chartA = new Bounds2d(new(domain.U.Min, seamClock), domain.V);
        var chartB = new Bounds2d(new(seamClock, domain.U.Max), domain.V);
        BrepFace[] faces =
        [
            .. source.Faces,
            new(surface.Extract(chartA), [roundLoopA], orientation, surfaceLabel: ring, modeledDomain: chartA),
            new(surface.Extract(chartB), [roundLoopB], orientation, surfaceLabel: ring, modeledDomain: chartB),
        ];
        faces[fit.Cap.Index] = roundedCap;
        var candidate = new Brep(vertices, edges, loops, faces, shells, source.Regions.ToArray(), tolerance: source.Tolerance);
        if (!candidate.IsManifoldSolid)
            return false;
        foreach (var edge in new[] { fit.First.Rim, fit.Last.Rim, firstWall, lastWall, fit.Chord, fit.Seam,
                     fit.First.Ellipse, fit.Last.Ellipse, firstRib, lastRib, seamRib }.Distinct())
            if (!TryCertifyDraftedArcTrims(candidate, edge, tolerance, token))
                return false;

        if (!TryCoverDraftedArcContactRoundoff(candidate, [fit.First.Corner, fit.Last.Corner, fit.SeamVertex, firstFoot, jointFoot, lastFoot],
                ring.MajorRadius + ring.MinorRadius, tolerance, token, out var covered) ||
            !covered.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !covered.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        result = covered;
        return true;

        DraftedCylinderArcRib ReadRib(TorusPlaneIntersectionCurve rib)
        {
            var capFirst = rib.TorusParameters.ControlPoints[0].Y == domain.V.Max;
            var curve = capFirst ? rib.Curve : rib.Curve.Reverse();
            var torus = capFirst ? rib.TorusParameters : rib.TorusParameters.Reverse();
            var flat = capFirst ? rib.PlaneParameters : rib.PlaneParameters.Reverse();
            return new(curve, torus, flat, torus.ControlPoints[0].X, torus.ControlPoints[^1].X,
                curve.ControlPoints[0], curve.ControlPoints[^1]);
        }

        bool TryReadJoinClock(double v, Point3d point, out double clock)
        {
            clock = 0;
            var iso = surface.CreateIsoCurveAtV(v);
            var drop = iso.DropPoint(point, new(CurvePointQuery.Intersect, tolerance / 16), domain.U).Solution;
            if (drop is not { IsRange: false } hit || hit.Distance > tolerance / 16 ||
                !(domain.U.Min < hit.Parameters.Min && hit.Parameters.Min < domain.U.Max))
                return false;
            clock = hit.Parameters.Min;
            return true;
        }

        BrepEdge ArcEdge(double v, ParameterInterval range, BrepVertexId a, BrepVertexId b) =>
            new(surface.CreateIsoCurveAtV(v, range), range, a, b);

        static ICurve3d IsoTrim(ParameterInterval clock, double v) =>
            new BSplineCurve(1, [new(clock.Min, v, 0), new(clock.Max, v, 0)], [clock.Min, clock.Min, clock.Max, clock.Max]);

        bool TryReadWallRail(DraftedCylinderArcSide side, BrepEdgeId rail, [NotNullWhen(true)] out ICurve3d? onWall)
        {
            onWall = null;
            var face = source.GetFace(side.Wall);
            var window = face.ModeledDomain ?? face.Surface.ActiveSurfaceBounds;
            var oldRim = source.GetEdge(side.Rim);
            var authored = source.GetLoop(face.Loops[0]).Edges.ToArray().Single(use => use.Edge == side.Rim).ParameterCurve;
            if (BrepCurveGeometry.ReadExactAffineSpline(authored, oldRim.Interval) is not { } oldTrim ||
                !TryReadOpenIsoTrim(face.Surface, oldTrim, out var a, out var b) ||
                edges[rail.Index].Curve is not BSplineCurve { Degree: 2 } spatial)
                return false;

            var angularU = a.Y == b.Y;
            var angular = angularU ? window.U : window.V;
            var axial = angularU ? window.V : window.U;
            var seamFromStart = oldRim.StartVertex == fit.SeamVertex;
            var seamUv = seamFromStart ? a : b;
            var farUv = seamFromStart ? b : a;
            var oldSeam = angularU ? seamUv.X : seamUv.Y;
            var oldFar = angularU ? farUv.X : farUv.Y;
            var startPoint = spatial.ControlPoints[0];
            var endPoint = spatial.ControlPoints[^1];
            var startsAtSeam = Near(startPoint, wallJoin, tolerance / 16);
            if (startsAtSeam == Near(endPoint, wallJoin, tolerance / 16))
                return false;

            var low = AtWall(oldSeam, axial.Min);
            var high = AtWall(oldSeam, axial.Max);
            if (!high.OffsetFrom(low).TryGetLengthAndDirection(out var height, out var axis))
                return false;
            var station = axial.Evaluate(wallJoin.OffsetFrom(low).Dot(axis) / height);
            if (!(axial.Min < station && station < axial.Max) || !Near(AtWall(oldSeam, station), wallJoin, tolerance / 16))
                return false;

            var iso = angularU ? face.Surface.CreateIsoCurveAtV(station) : face.Surface.CreateIsoCurveAtU(station);
            var farPoint = startsAtSeam ? endPoint : startPoint;
            if (!ReadPoint(iso, angular, farPoint, out var newFar) ||
                !(Math.Sign(newFar - oldSeam) == Math.Sign(oldFar - oldSeam) && newFar != oldSeam))
                return false;
            var held = new ParameterInterval(oldSeam, newFar);
            var clock = edges[rail.Index].Interval;
            var first = startsAtSeam ? oldSeam : newFar;
            var last = startsAtSeam ? newFar : oldSeam;
            var stations = new SortedDictionary<double, double> { [clock.Min] = first, [clock.Max] = last };
            var slack = OpenChartRoundoff(clock);
            foreach (var knot in iso.Knots)
            {
                token.ThrowIfCancellationRequested();
                if (!(held.Min < knot && knot < held.Max))
                    continue;
                if (Brep.FindInteriorRimParameter(edges[rail.Index], iso.Evaluate(knot), tolerance / 16) is not { } t ||
                    !(clock.Min < t && t < clock.Max))
                    return false;
                stations[t] = knot;
            }
            foreach (var knot in spatial.Knots)
            {
                token.ThrowIfCancellationRequested();
                if (!(clock.Min < knot && knot < clock.Max) || stations.Keys.Any(parameter => Math.Abs(parameter - knot) <= slack))
                    continue;
                if (!ReadPoint(iso, held, spatial.Evaluate(knot), out var t))
                    return false;
                stations.Add(knot, t);
            }

            // Within each pair of rational quadratic circle spans, the corresponding parameter
            // is a fractional linear function of the spatial clock. Three stations determine it.
            var keys = stations.Keys.ToList();
            var values = stations.Values.ToArray();
            var controls = new HomogeneousPoint2d[keys.Count];
            var weight = 1d;
            controls[0] = Control(first, weight);
            var direction = Math.Sign(last - first);
            for (var i = 1; i < keys.Count; i++)
            {
                token.ThrowIfCancellationRequested();
                var middle = new ParameterInterval(keys[i - 1], keys[i]).Midpoint;
                if (Math.Sign(values[i] - values[i - 1]) != direction || !held.Contains(values[i]) ||
                    !ReadPoint(iso, held, spatial.Evaluate(middle), out var value))
                    return false;
                var ratio = (value - values[i - 1]) / (values[i] - value);
                weight *= ratio;
                if (!(ratio > 0 && weight > 0 && double.IsFinite(weight)))
                    return false;
                controls[i] = Control(values[i], weight);
            }
            var map = new HomogeneousBSplineCurve2d(1, controls, SurfaceIntersections.ClampedKnots(keys, 1));
            if (!map.EmbeddedCurve.TryToBSplineCurve(out var trace) ||
                !CurveGapQueries.TryBoundLiftGapInDomain(spatial, map, face.Surface, window, clock, tolerance, token,
                    out _, usePolynomialPieces: true) &&
                !CheckDraftedArcLiftInModeledChart(face.Surface, window, trace, spatial, tolerance))
                return false;

            var span = source.ClassifyFaceCurve(side.Wall, new CurveOnSurface(face.Surface, trace, window), tolerance, token);
            if (span.Intervals.IsEmpty)
                return false;
            foreach (var part in span.Intervals)
                if (part.Midpoint.Classification.Location != BrepFacePointLocation.Interior)
                    return false;
            onWall = map;
            return true;

            Point3d AtWall(double u, double v) => angularU ? face.Surface.Evaluate(u, v) : face.Surface.Evaluate(v, u);

            HomogeneousPoint2d Control(double coordinate, double w) =>
                new(angularU ? new(coordinate * w, station * w) : new(station * w, coordinate * w), w);

            bool ReadPoint(BSplineCurve reference, ParameterInterval interval, Point3d point, out double t)
            {
                t = 0;
                if (reference.DropPoint(point, new(CurvePointQuery.Intersect, tolerance / 16), interval).Solution is
                    not { IsRange: false } hit || hit.Distance > tolerance / 16)
                    return false;
                t = hit.Parameters.Min;
                return true;
            }
        }

        bool Clip(BrepEdgeId id, BrepVertexId oldVertex, BrepVertexId newVertex)
        {
            var edge = source.GetEdge(id);
            if (edge.MassAttribute is not null ||
                source.ClosestPointOnEdge(id, vertices[newVertex.Index].Point, tolerance / 8) is not
                    { EdgeParameter: { } at, Distance: var gap } || gap > tolerance / 8)
                return false;
            var pending = clipped.TryGetValue(id, out var existing) ? existing : edge;
            if (!(pending.Interval.Min < at && at < pending.Interval.Max))
                return false;
            pending = edge.StartVertex == oldVertex
                ? pending with { Interval = new(at, pending.Interval.Max), StartVertex = newVertex }
                : pending with { Interval = new(pending.Interval.Min, at), EndVertex = newVertex };
            clipped[id] = pending.WithNativeCarrier(edge.IsNativeBareLine, edge.NativeLineBasis);
            return true;
        }

        bool Rewrite(BrepFaceId face, BrepLoopId loop)
        {
            var original = source.GetLoop(loop);
            if (original.TrimCount != original.Edges.Length)
                return false;
            var changed = new List<BrepEdgeUse>(original.TrimCount);
            foreach (var use in original.Edges)
            {
                if (use.Edge == fit.First.Rim || use.Edge == fit.Last.Rim)
                {
                    var firstSide = use.Edge == fit.First.Rim;
                    var cap = face == fit.Cap;
                    var id = cap ? use.Edge : firstSide ? firstWall : lastWall;
                    var oldEdge = source.GetEdge(use.Edge);
                    var beginning = firstSide ? fit.First.Corner : fit.SeamVertex;
                    var newTrim = cap ? firstSide ? firstOnCap : lastOnCap : firstSide ? firstOnWall : lastOnWall;
                    changed.Add(new(id, use.IsReversed ^ (oldEdge.StartVertex != beginning), newTrim));
                }
                else if (clipped.TryGetValue(use.Edge, out var kept))
                {
                    var previous = source.GetEdge(use.Edge);
                    if (!previous.Interval.HasSameBounds(use.ParameterCurve.DomainStart, use.ParameterCurve.DomainEnd))
                        return false;
                    var basis = use.ParameterCurve is BoundedUvCurve bounded ? bounded.Source : use.ParameterCurve;
                    changed.Add(use with { ParameterCurve = new BoundedUvCurve(basis, kept.Interval) });
                }
                else
                    changed.Add(use);
            }
            var boundary = new List<BrepEdgeUse>(changed.Count + 2);
            for (var i = 0; i < changed.Count; i++)
            {
                token.ThrowIfCancellationRequested();
                var use = changed[i];
                boundary.Add(use);
                var tail = Endpoint(use, tail: true);
                var head = Endpoint(changed[(i + 1) % changed.Count], tail: false);
                if (tail == head)
                    continue;
                if (face != fit.Flat || !Join(firstRib, first.OnFlat) && !Join(lastRib, last.OnFlat))
                    return false;

                bool Join(BrepEdgeId id, ICurve3d onFlat)
                {
                    var rib = edges[id.Index];
                    var reverse = tail == rib.EndVertex && head == rib.StartVertex;
                    if (!reverse && (tail != rib.StartVertex || head != rib.EndVertex) || boundary.Any(item => item.Edge == id))
                        return false;
                    boundary.Add(new(id, reverse, onFlat));
                    return true;
                }
            }
            if (boundary.Count != original.TrimCount + (face == fit.Flat ? 2 : 0))
                return false;
            loops[loop.Index] = new(boundary.ToArray());
            return true;
        }

        BrepVertexId? Endpoint(BrepEdgeUse use, bool tail) => tail != use.IsReversed
            ? edges[use.Edge.Index].EndVertex : edges[use.Edge.Index].StartVertex;

        bool OnRound(BrepLoopId roundLoop, BrepEdgeId id) => loops[roundLoop.Index].Edges.ToArray().Single(use => use.Edge == id).IsReversed;

        bool Direction(BrepShell shell, BrepFaceId face, BrepLoopId loop, BrepEdgeId id) =>
            shell.Faces.ToArray().Single(use => use.Face == face).IsReversed ^
            loops[loop.Index].Edges.ToArray().Single(use => use.Edge == id).IsReversed;
    }

    private static bool TryCertifyDraftedArcTrims(Brep body, BrepEdgeId id, double tolerance, CancellationToken token)
    {
        var radialUses = body.GetRadialEdgeUses(id);
        var edge = body.GetEdge(id);
        if (radialUses is not [var a, var b] || a == b || a.Face == b.Face && a.IsUpper == b.IsUpper ||
            BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } spatial)
            return false;
        spatial = spatial.Reparameterize(edge.Interval);
        foreach (var use in radialUses)
            if (!TryCertifyDraftedArcTrim(body, id, edge, spatial, use, tolerance, token))
                return false;
        return true;
    }

    private static bool TryCertifyDraftedArcTrim(Brep body, BrepEdgeId id, BrepEdge edge, BSplineCurve spatial,
        BrepEdgeUseReference use, double tolerance, CancellationToken token)
    {
        token.ThrowIfCancellationRequested();
        var face = body.GetFace(use.Face);
        var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
        if (trim.Edge != id || trim.IsReversed != use.IsUpper ||
            !edge.Interval.HasSameBounds(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd) ||
            BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, edge.Interval) is not { } uv)
            return false;
        uv = uv.Reparameterize(edge.Interval);
        var window = face.ModeledDomain ?? face.Surface.ActiveSurfaceBounds;
        var trace = new CurveOnSurface(face.Surface, uv, window);
        return trace.TryExtractExactIsoparametricCurve(edge.Interval, out var iso) &&
                CurveGapQueries.TryProveSplineCorrespondence(spatial, iso, edge.Interval, tolerance, token, out _) ||
            TryProveDraftedArcAffineTrim(face, uv, spatial, tolerance) ||
            CurveGapQueries.TryBoundLiftGapInDomain(spatial, uv, face.Surface, window, edge.Interval, tolerance,
                token, out _, usePolynomialPieces: true) ||
            CheckDraftedArcLiftInModeledChart(face.Surface, window, uv, spatial, tolerance);
    }

    private static bool TryProveDraftedArcAffineTrim(BrepFace face, BSplineCurve uv, BSplineCurve spatial,
        double tolerance)
    {
        var surface = face.Surface;
        if (surface is not { DegreeU: 1, DegreeV: 1, ControlPointCountU: 2, ControlPointCountV: 2, Weights.IsEmpty: true } ||
            !AffineSurfaceChart.TryCreate(surface, out var chart) || spatial.Weights.IsEmpty || uv.Degree != spatial.Degree ||
            !uv.Knots.SequenceEqual(spatial.Knots) || !uv.Weights.SequenceEqual(spatial.Weights))
            return false;

        var window = face.ModeledDomain ?? surface.ActiveSurfaceBounds;
        var plane = OpenBlendPlane(chart);
        var origin = new RoundedVector3d(plane.Origin);
        var axisU = new RoundedVector3d(plane.AxisU);
        var axisV = new RoundedVector3d(plane.AxisV);
        var uScale = axisU.ScaledLength();
        var vScale = axisV.ScaledLength();
        var formDebit = Brep.BoundEdgeTrimPlaneForm(plane, surface);
        var controls = spatial.ControlPoints;
        var roundoff = Math.Min(tolerance / 8, CertifiedGeometry.Gamma(1024) *
            Math.Max(1, controls.ToArray().Max(point => point.MaximumMagnitude)));
        for (var i = 0; i < controls.Length; i++)
        {
            if (!(spatial.Weights[i] > 0 && double.IsFinite(spatial.Weights[i])))
                return false;
            var point = uv.ControlPoints[i];
            var residual = (new RoundedVector3d(controls[i]) - origin - axisU * point.X - axisV * point.Y).ScaledLength();
            var clamp = uScale.TightMultiply(ClampDistance(point.X, window.U)).TightAdd(vScale.TightMultiply(ClampDistance(point.Y, window.V)));
            if (!(clamp.High <= roundoff && residual.TightAdd(clamp).TightAdd(formDebit).High <= tolerance))
                return false;
        }
        return true;

        static double ClampDistance(double coordinate, ParameterInterval domain) =>
            Math.Max(0, Math.Max(((RoundedInterval)domain.Min).TightSubtract(coordinate).High,
                ((RoundedInterval)coordinate).TightSubtract(domain.Max).High));
    }

    private static bool CheckDraftedArcLiftInModeledChart(BSplineSurface surface, Bounds2d window,
        BSplineCurve uv, BSplineCurve spatial, double tolerance)
    {
        // The Taylor lift uses the natural support domain. The positive UV control
        // hull must keep the actual trim within the face's modeled rectangle as well.
        var weights = uv.Weights;
        var controls = uv.ControlPoints;
        for (var i = 0; i < controls.Length; i++)
            if ((!weights.IsEmpty && !(weights[i] > 0 && double.IsFinite(weights[i]))) ||
                !window.Contains(new Point2d(controls[i].X, controls[i].Y)))
                return false;
        return CheckCylindricalEndLift(surface, uv, spatial, tolerance);
    }
}
