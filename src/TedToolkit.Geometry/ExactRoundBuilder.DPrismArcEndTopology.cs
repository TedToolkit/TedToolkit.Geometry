// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the two original bottom-loop visits in SolidCore's D-prism round.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed record DPrismArcRib(BSplineCurve Space, BSplineCurve OnRound, BSplineCurve OnBottom,
        Point3d CapUv, Point3d WallUv, bool CapFirst);

    internal static bool TryRoundDPrismArcEnd(Brep body, BrepEdgeId guide, double radius, double tolerance,
        [NotNullWhen(true)] out Brep? result, out BrepFaceId torus, CancellationToken cancellationToken = default)
    {
        result = null;
        torus = default;
        cancellationToken.ThrowIfCancellationRequested();
        try
        {
            if (!TryPrepareDPrismArcEndFit(body, guide, radius, tolerance, out var fit, cancellationToken) ||
                fit is not { Relation: DPrismArcEndRelation.Clear, Form: { } form, FirstRib: { } a, LastRib: { } b } ||
                !TryAssembleDPrismArcEnd(body, guide, fit, form, a, b, tolerance, cancellationToken, out result))
                return false;
            torus = new(body.Faces.Length);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryAssembleDPrismArcEnd(Brep body, BrepEdgeId guide, DPrismArcEndFit fit, SurfaceSplineForm form,
        TorusPlaneIntersectionCurve firstSection, TorusPlaneIntersectionCurve lastSection, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? result)
    {
        result = null;
        var front = body.GetFace(fit.FrontOwner);
        var cylinder = body.GetFace(fit.CylinderOwner);
        var domain = form.ModeledDomain;
        if (!AffineSurfaceChart.TryCreate(front.Surface, out var frontChart) ||
            !TryReadDPrismRib(fit.First, firstSection, out var first) || !TryReadDPrismRib(fit.Last, lastSection, out var last) ||
            Math.Sign(last.CapUv.X - first.CapUv.X) != Math.Sign(last.WallUv.X - first.WallUv.X) ||
            !TryReadDPrismWallRail(body, guide, cylinder, fit.First, fit.Last, form, first.WallUv, last.WallUv, tolerance, token,
                out var wallRail, out var wallUv, out var torusWallUv))
            return false;
        var railIncreasing = first.CapUv.X < last.CapUv.X;
        var capWindow = new ParameterInterval(first.CapUv.X, last.CapUv.X);
        var (capRail, _) = form.CreateIsoTrimAtV(domain.V.Max, capWindow);
        if (!railIncreasing)
            capRail = capRail.Reverse();
        if (!TryProjectStraightCliffTrim(capRail, frontChart, tolerance / 8, out var frontUv))
            return false;

        var originalSize = body.Edges.Length;
        var addedWall = new BrepEdgeId(originalSize);
        var firstRib = new BrepEdgeId(originalSize + 1);
        var lastRib = new BrepEdgeId(originalSize + 2);
        var firstWallVertex = new BrepVertexId(body.Vertices.Length);
        var lastWallVertex = new BrepVertexId(firstWallVertex.Index + 1);
        var vertices = new BrepVertex[body.Vertices.Length + 2];
        body.Vertices.CopyTo(vertices);
        vertices[fit.First.Corner.Index] = new(fit.First.CapContact);
        vertices[fit.Last.Corner.Index] = new(fit.Last.CapContact);
        vertices[firstWallVertex.Index] = new(fit.First.CylinderContact);
        vertices[lastWallVertex.Index] = new(fit.Last.CylinderContact);
        var edges = new BrepEdge[originalSize + 3];
        body.Edges.CopyTo(edges);
        edges[guide.Index] = Edge(capRail, fit.First.Corner, fit.Last.Corner);
        edges[addedWall.Index] = Edge(wallRail, firstWallVertex, lastWallVertex);
        edges[firstRib.Index] = RibEdge(first, fit.First.Corner, firstWallVertex);
        edges[lastRib.Index] = RibEdge(last, fit.Last.Corner, lastWallVertex);
        if (!Clip(fit.First.CapSide, fit.First.Corner, fit.First.Corner) ||
            !Clip(fit.Last.CapSide, fit.Last.Corner, fit.Last.Corner) ||
            !Clip(fit.First.CylinderSide, fit.First.Corner, firstWallVertex) ||
            !Clip(fit.Last.CylinderSide, fit.Last.Corner, lastWallVertex))
            return false;

        var frontLoop = front.Loops[0];
        var cylinderLoop = cylinder.Loops[0];
        var roundLoop = new BrepLoopId(body.Loops.Length);
        var roundFace = new BrepFaceId(body.Faces.Length);
        var loops = new BrepLoop[body.Loops.Length + 1];
        body.Loops.CopyTo(loops);
        if (!Rewrite(frontLoop, guide, frontUv, fit.First.CapSide, fit.Last.CapSide) ||
            !Rewrite(cylinderLoop, addedWall, wallUv, fit.First.CylinderSide, fit.Last.CylinderSide) ||
            !Rewrite(fit.BottomLoop, null, null, fit.First.CapSide, fit.Last.CapSide, fit.First.CylinderSide, fit.Last.CylinderSide))
            return false;
        BrepEdgeUse[] boundary =
        [
            new(guide, false, StraightTrim(edges[guide.Index].Interval, first.CapUv, last.CapUv)),
            new(lastRib, !last.CapFirst, last.OnRound),
            new(addedWall, true, torusWallUv),
            new(firstRib, first.CapFirst, first.OnRound)
        ];
        // Tube parameter increases from the cylinder rail to the front rail. The cyclic order above
        // is positive in UV only when the cap rail runs toward decreasing U.
        if (railIncreasing)
        {
            Array.Reverse(boundary);
            for (var i = 0; i < boundary.Length; i++)
                boundary[i] = boundary[i] with { IsReversed = !boundary[i].IsReversed };
        }
        loops[roundLoop.Index] = new(boundary);

        var shells = body.Shells.ToArray();
        bool? material = null;
        for (var i = 0; i < shells.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var shell = shells[i];
            var reversed = Direction(shell, fit.FrontOwner, frontLoop, guide) == UseDirection(roundLoop, guide);
            if (Direction(shell, fit.CylinderOwner, cylinderLoop, addedWall) == (reversed ^ UseDirection(roundLoop, addedWall)) ||
                Direction(shell, fit.BottomOwner, fit.BottomLoop, firstRib) == (reversed ^ UseDirection(roundLoop, firstRib)) ||
                Direction(shell, fit.BottomOwner, fit.BottomLoop, lastRib) == (reversed ^ UseDirection(roundLoop, lastRib)))
                return false;
            shells[i] = new(shell.Region, [.. shell.Faces, new(roundFace, reversed)], shell.WireEdges.ToArray(), shell.Vertex);
            if (!body.GetRegion(shell.Region).IsVoid)
                material = reversed;
        }
        if (material is not { } roundReversed)
            return false;
        BrepFace[] faces = [.. body.Faces, new(form.Spline, [roundLoop], roundReversed, surfaceLabel: form.Label, modeledDomain: domain)];
        var radial = new BrepEdgeUseReference[]?[edges.Length];
        for (var i = 0; i < originalSize; i++)
        {
            var id = new BrepEdgeId(i);
            if (id == guide || body.GetAuthoredRadialUses(i) is not { } previous)
                continue;
            radial[i] = Array.ConvertAll(previous, use =>
            {
                var loop = loops[faces[use.Face.Index].Loops[use.LoopIndex].Index];
                var index = Enumerable.Range(0, loop.TrimCount).Single(j => loop.GetTrim(j).Edge == id &&
                    loop.GetTrim(j).IsReversed == use.IsUpper);
                return use with { TrimIndex = index };
            });
        }
        var regions = body.Regions.ToArray();
        var candidate = new Brep(vertices, edges, loops, faces, shells, regions, radial, tolerance: body.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        var generated = new[] { fit.First.Corner, fit.Last.Corner, firstWallVertex, lastWallVertex };
        var roundoff = Math.Min(tolerance / 16, CertifiedGeometry.Gamma(256) *
            Math.Max(1, vertices.Max(vertex => vertex.Point.MaximumMagnitude)));
        if (!TryCoverTaperedWedgeRoundoff(candidate, generated, roundoff, out var covered))
            return false;
        candidate = new Brep(covered, edges, loops, faces, shells, regions, radial, tolerance: body.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        foreach (var edge in new[] { guide, addedWall, fit.First.CapSide, fit.Last.CapSide,
                     fit.First.CylinderSide, fit.Last.CylinderSide })
            if (!HasCertifiedTwoOwnerTrims(candidate, edge, tolerance, requireSameClock: true, token))
                return false;
        // Both traces were certified on the original bottom chart and this exact torus form.
        // The edit keeps each original spatial and UV spline on its complete certified window.
        if (!KeepsCertifiedRib(firstRib, first) || !KeepsCertifiedRib(lastRib, last) ||
            !candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !candidate.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        result = candidate;
        return true;

        bool TryReadDPrismRib(DPrismArcEndContact site, TorusPlaneIntersectionCurve section,
            [NotNullWhen(true)] out DPrismArcRib? rib)
        {
            rib = null;
            var forward = Near(section.Curve.ControlPoints[0], site.CapContact, tolerance / 8);
            var uv = section.TorusParameters.ControlPoints;
            var cap = forward ? uv[0] : uv[^1];
            var wall = forward ? uv[^1] : uv[0];
            if (cap.Y != domain.V.Max || wall.Y != domain.V.Min)
                return false;
            rib = new(section.Curve, section.TorusParameters, section.PlaneParameters, cap, wall, forward);
            return true;
        }

        bool KeepsCertifiedRib(BrepEdgeId id, DPrismArcRib rib)
        {
            var edge = candidate.GetEdge(id);
            if (!ReferenceEquals(edge.Curve, rib.Space) || !ReferenceEquals(candidate.GetFace(roundFace).NurbsForm, form.Spline) ||
                !ReferenceEquals(candidate.GetFace(fit.BottomOwner), body.GetFace(fit.BottomOwner)) ||
                candidate.GetRadialEdgeUses(id) is not [var a, var b] || a.Face == b.Face)
                return false;
            return Matches(a) && Matches(b);

            bool Matches(BrepEdgeUseReference use)
            {
                var face = candidate.GetFace(use.Face);
                var current = candidate.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                var parameters = use.Face == roundFace ? rib.OnRound : use.Face == fit.BottomOwner ? rib.OnBottom : null;
                return parameters is not null && ReferenceEquals(current.ParameterCurve, parameters) &&
                    edge.Interval.HasSameBounds(parameters.DomainStart, parameters.DomainEnd);
            }
        }

        bool Clip(BrepEdgeId id, BrepVertexId prior, BrepVertexId target)
        {
            var original = body.GetEdge(id);
            if (body.ClosestPointOnEdge(id, vertices[target.Index].Point, 0) is not { EdgeParameter: { } parameter, Distance: var gap } ||
                !(gap <= tolerance / 8 && original.Interval.Min < parameter && parameter < original.Interval.Max))
                return false;
            edges[id.Index] = original.StartVertex == prior
                ? original with { StartVertex = target, Interval = new(parameter, original.Interval.Max) }
                : original with { EndVertex = target, Interval = new(original.Interval.Min, parameter) };
            return true;
        }

        bool Rewrite(BrepLoopId loop, BrepEdgeId? replacement, ICurve3d? uv, params BrepEdgeId[] clipped)
        {
            var original = body.GetLoop(loop);
            var edited = new List<BrepEdgeUse>(original.TrimCount + 2);
            foreach (var use in original.Edges)
                edited.Add(use.Edge == guide && replacement is { } rail && uv is not null
                    ? new(rail, use.IsReversed, uv)
                    : clipped.Contains(use.Edge) ? use with
                    {
                        ParameterCurve = new BoundedUvCurve(use.ParameterCurve is BoundedUvCurve checkedUse ? checkedUse.Source : use.ParameterCurve,
                            edges[use.Edge.Index].Interval)
                    } : use);
            var joined = new List<BrepEdgeUse>(edited.Count + 2);
            foreach (var (use, index) in edited.Select((use, index) => (use, index)))
            {
                joined.Add(use);
                var next = edited[(index + 1) % edited.Count];
                var tail = Endpoint(use, tail: true);
                var head = Endpoint(next, tail: false);
                if (tail == head)
                    continue;
                if (loop != fit.BottomLoop || !Join(firstRib, first.OnBottom) && !Join(lastRib, last.OnBottom))
                    return false;

                bool Join(BrepEdgeId id, BSplineCurve parameters)
                {
                    var edge = edges[id.Index];
                    var reverse = tail == edge.EndVertex && head == edge.StartVertex;
                    if (!reverse && (tail != edge.StartVertex || head != edge.EndVertex) || joined.Any(use => use.Edge == id))
                        return false;
                    joined.Add(new(id, reverse, parameters));
                    return true;
                }
            }
            if (joined.Count != original.TrimCount + (loop == fit.BottomLoop ? 2 : 0))
                return false;
            loops[loop.Index] = new(joined.ToArray());
            return true;
        }

        BrepVertexId? Endpoint(BrepEdgeUse use, bool tail) => tail != use.IsReversed
            ? edges[use.Edge.Index].EndVertex : edges[use.Edge.Index].StartVertex;
        bool UseDirection(BrepLoopId loop, BrepEdgeId edge) => loops[loop.Index].Edges.ToArray().Single(use => use.Edge == edge).IsReversed;
        bool Direction(BrepShell shell, BrepFaceId face, BrepLoopId loop, BrepEdgeId edge) =>
            shell.Faces.ToArray().Single(use => use.Face == face).IsReversed ^ UseDirection(loop, edge);
        static BrepEdge Edge(BSplineCurve curve, BrepVertexId a, BrepVertexId b) => new(curve, new(curve.DomainStart, curve.DomainEnd), a, b);
        static BrepEdge RibEdge(DPrismArcRib rib, BrepVertexId cap, BrepVertexId wall) =>
            rib.CapFirst ? Edge(rib.Space, cap, wall) : Edge(rib.Space, wall, cap);
        static BSplineCurve2d StraightTrim(ParameterInterval clock, Point3d a, Point3d b) =>
            new(1, [new(a.X, a.Y), new(b.X, b.Y)], [clock.Min, clock.Min, clock.Max, clock.Max]);
    }

    private static bool TryReadDPrismWallRail(Brep body, BrepEdgeId guide, BrepFace wall,
        DPrismArcEndContact first, DPrismArcEndContact last, SurfaceSplineForm torus, Point3d firstRoundUv, Point3d lastRoundUv,
        double tolerance, CancellationToken token, [NotNullWhen(true)] out BSplineCurve? rail,
        [NotNullWhen(true)] out BSplineCurve? wallUv, [NotNullWhen(true)] out HomogeneousBSplineCurve2d? roundUv)
    {
        rail = null;
        wallUv = null;
        roundUv = null;
        var edge = body.GetEdge(guide);
        var trim = body.GetLoop(wall.Loops[0]).Edges.ToArray().Single(use => use.Edge == guide).ParameterCurve;
        if (!TryReadOpenIsoTrim(wall.Surface, trim, out var a, out var b) ||
            BrepCurveGeometry.ReadExactAffineSpline(trim, edge.Interval) is not { } originalUv ||
            BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { Degree: 2 } original)
            return false;
        var translation = first.CylinderContact.OffsetFrom(body.GetVertex(first.Corner).Point);
        var translated = BSplineCurve.FromControlNet(original.Degree,
            original.ControlPoints.ToArray().Select(point => point.Along(translation, 1)).ToArray(), original.Knots, original.Weights);
        var domain = wall.ModeledDomain ?? wall.Surface.ActiveSurfaceBounds;
        var angularU = a.Y == b.Y;
        var axial = angularU ? domain.V : domain.U;
        var u = angularU ? a.X : a.Y;
        var low = Wall(u, axial.Min);
        var high = Wall(u, axial.Max);
        if (!high.OffsetFrom(low).TryGetLengthAndDirection(out var height, out var direction))
            return false;
        var fixedAxis = axial.Evaluate(first.CylinderContact.OffsetFrom(low).Dot(direction) / height);
        if (!(axial.Min < fixedAxis && fixedAxis < axial.Max) ||
            !Near(Wall(u, fixedAxis), first.CylinderContact, tolerance / 8) ||
            !Near(Wall(angularU ? b.X : b.Y, fixedAxis), last.CylinderContact, tolerance / 8))
            return false;
        var edited = BSplineCurve.FromControlNet(originalUv.Degree, originalUv.ControlPoints.ToArray().Select(point =>
            angularU ? point with { Y = fixedAxis } : point with { X = fixedAxis }).ToArray(), originalUv.Knots, originalUv.Weights);
        if (!CurveGapQueries.TryBoundLiftGapInDomain(translated, edited, wall.Surface, domain, edge.Interval, tolerance, token, out _) ||
            !TryMapDPrismRailClock(body, guide, translated, translation, torus, firstRoundUv, lastRoundUv, tolerance, token, out roundUv))
            return false;
        (rail, wallUv) = (translated, edited);
        return true;

        Point3d Wall(double angle, double height) => angularU ? wall.Surface.Evaluate(angle, height) : wall.Surface.Evaluate(height, angle);
    }

    private static bool TryMapDPrismRailClock(Brep body, BrepEdgeId guide, BSplineCurve rail, Vector3d translation,
        SurfaceSplineForm torus, Point3d first, Point3d last, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out HomogeneousBSplineCurve2d? trim)
    {
        trim = null;
        if (torus.Label is not TorusFaceLabel label)
            return false;
        var domain = torus.ModeledDomain;
        var window = new ParameterInterval(first.X, last.X);
        var range = new ParameterInterval(rail.DomainStart, rail.DomainEnd);
        var stations = new SortedDictionary<double, double> { [range.Min] = first.X, [range.Max] = last.X };
        var knotSlack = OpenChartRoundoff(range);
        foreach (var u in torus.Spline.KnotsU)
        {
            token.ThrowIfCancellationRequested();
            if (!(window.Min < u && u < window.Max))
                continue;
            var point = torus.Spline.Evaluate(u, domain.V.Min).Along(translation, -1);
            if (body.ClosestPointOnEdge(guide, point, 0) is not { EdgeParameter: { } parameter, Distance: var gap } ||
                !(gap <= tolerance / 8 && range.Min < parameter && parameter < range.Max))
                return false;
            stations[parameter] = u;
        }
        foreach (var knot in rail.Knots)
            if (range.Min < knot && knot < range.Max && !stations.Keys.Any(parameter => Math.Abs(parameter - knot) <= knotSlack))
                stations.Add(knot, At(knot));
        var parameters = stations.Keys.ToList();
        var values = stations.Values.ToArray();
        var controls = new HomogeneousPoint2d[parameters.Count];
        controls[0] = new(new(first.X, domain.V.Min), 1);
        var weight = 1d;
        for (var i = 1; i < values.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var cell = new ParameterInterval(parameters[i - 1], parameters[i]);
            var midpoint = At(cell.Midpoint);
            // On a rational circular Bezier arc, any other rational angular chart on the
            // same circle differs by a fractional linear map. The two ends and midpoint
            // fix its ratio of endpoint weights. Certify the resulting lift over every span.
            var ratio = (midpoint - values[i - 1]) / (values[i] - midpoint);
            weight *= ratio;
            if (!(ratio > 0 && double.IsFinite(weight) && weight > 0 && window.Contains(values[i])))
                return false;
            controls[i] = new(new(weight * values[i], weight * domain.V.Min), weight);
        }
        var map = new HomogeneousBSplineCurve2d(1, controls, SurfaceIntersections.ClampedKnots(parameters, 1));
        if (!CurveGapQueries.TryBoundLiftGapInDomain(rail, map, torus.Spline, domain, range, tolerance, token, out _))
            return false;
        trim = map;
        return true;

        double At(double parameter)
        {
            var point = label.Frame.ToLocal(rail.Evaluate(parameter));
            var angle = Math.Atan2(point.Y, point.X);
            return torus.ToSplineParameters(new(angle < 0 ? angle + Math.Tau : angle, 0)).X;
        }
    }
}
