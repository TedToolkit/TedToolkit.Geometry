// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts offsetting the toroidal bend in surface/torus.rs and the closed-bend case in offset/offset_executive/p2.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record ThickenedCupRim(BrepEdgeId Edge, BrepVertexId Vertex, Circle3d Circle, BSplineCurve Curve);

    private Brep? TryThickenClosedToroidalBendCup(double thickness, bool symmetric, double? tolerance,
        CancellationToken cancellationToken, bool trackLineage, out CupThickeningLineage? lineage)
    {
        lineage = null;
        if ((_faces.Length, _edges.Length, _vertices.Length, _loops.Length, _shells.Length) != (3, 6, 4, 4, 1) ||
            !IsOrientedSheet || _shells[0].Vertex is not null || !_shells[0].WireEdges.IsEmpty)
            return null;
        var reach = tolerance ?? (Tolerance > 0 ? Tolerance : DefaultTolerance);
        if (!(reach > 0 && double.IsFinite(reach)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (!(Math.Abs(thickness) <= 1e6 && Math.Abs(thickness) >= 2 * reach))
            throw new ArgumentOutOfRangeException(nameof(thickness));
        var inset = symmetric ? .5 * Math.Abs(thickness) : -thickness;
        cancellationToken.ThrowIfCancellationRequested();
        var proof = Math.Min(reach, Tolerance) / 64;
        if (!(proof > 0) || _faces.Any(face => face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
                face.DraftedSurface is not null || face.ScrewSweepDefinition is not null || face.NativeScrewProvenance is not null ||
                face.SurfaceLabel is not null))
            return null;
        if (symmetric &&
            (_faces.Any(face => face.MassAttribute is not null || face.Plane is not null ||
                face.ModeledDomain is not null || face.Tolerance != 0) ||
            _edges.Any(edge => edge.MassAttribute is not null || edge.CurveLabel is not null ||
                edge.RayTraversalIsReversed || edge.Tolerance != 0) ||
            _vertices.Any(vertex => vertex.MassAttribute is not null || vertex.Tolerance != 0)))
            return null;

        var floor = new BrepFaceId(Array.FindIndex(_faces, face => face.Loops.Length == 2));
        var bend = new BrepFaceId(Array.FindIndex(_faces, face => face.Surface is { DegreeU: 2, DegreeV: 2 }));
        if (floor.Index < 0 || bend.Index < 0 || floor == bend)
            return null;
        var wall = new BrepFaceId(3 - floor.Index - bend.Index);
        var floorFace = GetFace(floor);
        var bendFace = GetFace(bend);
        var wallFace = GetFace(wall);
        if (!AffineSurfaceChart.TryCreate(floorFace.Surface, out var floorChart) ||
            floorFace.Loops.ToArray().Any(loop => GetLoop(loop).TrimCount != 1) ||
            !bendFace.Surface.TryRecognizeAnalyticSupport(0, out var bendSupport, cancellationToken: cancellationToken) ||
            !bendSupport.IsCertified || bendSupport.Support is not TorusSurface3d torus ||
            !wallFace.Surface.TryRecognizeAnalyticSupport(0, out var wallSupport, cancellationToken: cancellationToken) ||
            !wallSupport.IsCertified || wallSupport.Support is not CylinderSurface3d cylinder ||
            TryReadOffsetSplineSides(bendFace) is not { } bendSides)
            return null;

        var rims = new List<ThickenedCupRim>(4);
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = new BrepEdgeId(i);
            if (!TryBoundEdgeTrimGap(id, proof, out _, cancellationToken))
                return null;
            if (ReadThickenedCupRim(id, proof, cancellationToken) is { } rim)
                rims.Add(rim);
        }
        if (rims.Count != 4 || FindRim(floor) is not { } hole || FindRim(floor, bend) is not { } floorJoin ||
            FindRim(bend, wall) is not { } wallJoin || FindRim(wall) is not { } lip ||
            GetFaceEdgeIds(floor, outerLoopOnly: true) is not [var outer] || outer != floorJoin.Edge ||
            ReadPeriodicBand(wallFace, wallJoin.Edge) is not { Swapped: false, ContactRow: 0 } wallBand ||
            wallBand.Top.Edge != lip.Edge || !IsSelfSeam(wallBand.Seam, wall) ||
            ReadBendSide(SurfaceBoundarySides.MinimumV).Edge != floorJoin.Edge ||
            ReadBendSide(SurfaceBoundarySides.MaximumV).Edge != wallJoin.Edge ||
            ReadBendSide(SurfaceBoundarySides.MinimumU).Edge is not { } bendSeam ||
            ReadBendSide(SurfaceBoundarySides.MaximumU).Edge != bendSeam ||
            !IsSelfSeam(bendSeam, bend) || bendSeam == wallBand.Seam)
            return null;

        var floorStart = GetVertex(hole.Vertex).Point;
        var floorEnd = GetVertex(floorJoin.Vertex).Point;
        var wallStart = GetVertex(wallJoin.Vertex).Point;
        var wallEnd = GetVertex(lip.Vertex).Point;
        if (!wallEnd.OffsetFrom(wallStart).TryNormalizeDirection(out var axis))
            return null;
        var floorRun = floorEnd.OffsetFrom(floorStart);
        if (!floorRun.Subtract(axis.Scale(floorRun.Dot(axis))).TryNormalizeDirection(out var phase))
            return null;

        // Hold the seam stations and the opposite point of the hole's raw full-circle clock.
        // A fitted circle center can move the axis by a few ulps even for an exact axial input.
        var holeEdge = GetEdge(hole.Edge);
        var opposite = holeEdge.Curve.Evaluate(holeEdge.Interval.Evaluate(.5));
        var holeRadius = .5 * floorStart.GetSignedProjection(opposite, phase);
        var origin = floorStart.Along(phase, -holeRadius);
        if (!Frame3d.TryCreateFromStep(origin, axis, phase, out var frame))
            return null;
        var top = wallEnd.GetSignedProjection(origin, axis);
        var wallStation = wallStart.GetSignedProjection(origin, axis);
        var major = floorEnd.GetSignedProjection(origin, frame.XAxis);
        var outerRadius = wallEnd.GetSignedProjection(origin, phase);
        // The nominal tube radius is the difference of the held radial stations. A stored
        // tangent vertex can differ from its nominal axial station by spline roundoff.
        var minor = outerRadius - major;
        var movedWallRadius = outerRadius - inset;
        var movedBendRadius = minor - inset;
        var regular = movedBendRadius > 32 * proof;
        var scale = Math.Max(top, outerRadius);
        if (trackLineage && (symmetric || regular && !(major - movedBendRadius > 32 * proof)))
            return null;
        if (!(movedWallRadius > holeRadius + 32 * proof && top > inset + 32 * proof &&
                holeRadius > 32 * proof && minor > 32 * proof && major > minor + 32 * proof && major > holeRadius + 32 * proof) ||
            (inset < 0 && !(double.IsFinite(movedWallRadius) && double.IsFinite(movedBendRadius) &&
                movedWallRadius - outerRadius > 32 * proof && top - minor > 32 * proof)) ||
            (symmetric && !(regular && major - (minor + inset) > 32 * proof && top - minor > 32 * proof)) ||
            Math.Abs(wallStation - minor) > proof ||
            (!regular && !(movedBendRadius < -32 * proof ||
                inset == minor && PointsAgree(floorEnd.Along(axis, inset), wallStart.Along(frame.XAxis, -inset)))) ||
            Math.Abs(torus.MajorRadius - major) > proof || Math.Abs(torus.MinorRadius - minor) > proof ||
            Math.Abs(cylinder.Radius - outerRadius) > proof ||
            floorChart.Frame.ZAxis.Cross(axis).Length * scale > proof ||
            Math.Abs(origin.GetSignedProjection(floorChart.Frame.Origin, floorChart.Frame.ZAxis)) > proof ||
            torus.Frame.ZAxis.Cross(axis).Length * scale > proof ||
            !PointsAgree(torus.Frame.Origin, origin.Along(axis, minor)) ||
            !MatchesRim(hole, holeRadius, 0) || !MatchesRim(floorJoin, major, 0) ||
            !MatchesRim(wallJoin, major + minor, minor) || !MatchesRim(lip, major + minor, top) ||
            !MatchesWall() ||
            !Frame3d.TryCreateFromStep(Section(major, minor), frame.YAxis.Scale(-1), axis.Scale(-1), out var bendFrame) ||
            !MatchesBend(bendFace.Surface, CreateBend(bendFrame, minor)) || !HasNormal(floor, axis.Scale(-1)) ||
            !HasNormal(wall, RadialAt(wall)) ||
            !HasNormal(bend, TubeAtBend()) ||
            !CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return null;

        if (symmetric)
            return BuildSymmetricCup(bendFrame);

        // The regular offset keeps the tube center. The opposite skin follows its quarter in reverse from the moved lip.
        // If it collapses, only the meeting of the offset plane and cylinder remains.
        var movedLip = Section(movedWallRadius, top);
        var movedWallFoot = Section(movedWallRadius, regular ? minor : inset);
        var movedFloorEnd = regular ? Section(major, inset) : movedWallFoot;
        var movedHole = Section(holeRadius, inset);
        var movedWallSection = Line(movedLip, movedWallFoot);
        var holeWallSection = Line(movedHole, floorStart);
        var section = new List<BSplineCurve>(regular ? 5 : 4)
        {
            Line(wallEnd, movedLip),
            movedWallSection,
        };
        BSplineCurve? movedBend = null;
        if (regular)
        {
            movedBend = CreateBend(bendFrame, movedBendRadius).Reverse();
            if (!PointsAgree(movedBend.ControlPoints[0], movedWallFoot) ||
                !PointsAgree(movedBend.ControlPoints[^1], movedFloorEnd))
                return null;
            section.Add(movedBend);
        }
        section.Add(Line(movedFloorEnd, movedHole));
        section.Add(holeWallSection);
        var closure = BrepPrimitives.CreateRotationalSweep(section.ToArray(), origin, axis, 360, tolerance: proof).WithTolerance(reach);
        if (!closure.IsOrientedSheet || closure._faces.Length != section.Count ||
            (inset < 0 && !MatchesOutwardBend(closure, movedBend)) ||
            !TryMatchThickenedCupRims(closure, hole, lip, proof, cancellationToken, out var closureRims))
            return null;
        var sewn = BrepStitcher.ClosePreparedOpening(this, closure, proof, out var edgeOrigins);
        var result = sewn.Body.WithTolerance(reach);
        if (!sewn.ProducesSolid || sewn.StitchedEdgeCount != 2 ||
            !RetainsThickenedCupSource(result, edgeOrigins, hole.Edge, lip.Edge) ||
            !IsValidCup(result, regular ? (8, 13, 8, 11) : (7, 11, 7, 10)))
            return null;
        if (trackLineage)
        {
            var lipStep = new CupThickeningStep((lip.Edge, Orbit(movedWallRadius, top), true));
            var floorStep = new CupThickeningStep((hole.Edge, Orbit(holeRadius, inset), true), floor);
            var holeStep = new CupThickeningStep((hole.Edge, hole.Curve, false), Seam: (holeWallSection, null, null));
            CupThickeningStep[] chain = regular
                ? [
                    lipStep,
                    new((wallJoin.Edge, Orbit(movedWallRadius, minor), true), wall,
                        (movedWallSection, wallBand.Seam, Line(wallStart, wallEnd))),
                    new((floorJoin.Edge, Orbit(major, inset), true), bend,
                        (movedBend!, bendSeam, CreateBend(bendFrame, minor))),
                    floorStep,
                    holeStep,
                ]
                : [
                    lipStep,
                    new((wallJoin.Edge, Orbit(movedWallRadius, inset), true), wall,
                        (movedWallSection, wallBand.Seam, Line(wallStart, wallEnd)), OtherOffsetRimSource: floorJoin.Edge),
                    floorStep,
                    holeStep,
                ];
            lineage = ReadCupThickeningLineage(closure, result, edgeOrigins, closureRims, lip.Edge, chain,
                regular ? null : bendSeam, proof, cancellationToken);
            if (lineage is null)
                return null;
        }
        return result;

        Brep? BuildSymmetricCup(Frame3d arcFrame)
        {
            // SolidCore offsets by -thickness/2 first and then shells by thickness. Both supported
            // signs produce the same two regular skins with opposite directions along the meridian.
            var outerFloor = Section(holeRadius, -inset);
            var outerFloorEnd = Section(major, -inset);
            var outerWallFoot = Section(outerRadius + inset, minor);
            var outerLip = Section(outerRadius + inset, top);
            var innerLip = Section(movedWallRadius, top);
            var innerWallFoot = Section(movedWallRadius, minor);
            var innerFloorEnd = Section(major, inset);
            var innerFloor = Section(holeRadius, inset);
            var outerBend = CreateBend(arcFrame, minor + inset);
            var innerBend = CreateBend(arcFrame, movedBendRadius).Reverse();
            if (!PointsAgree(outerBend.ControlPoints[0], outerFloorEnd) ||
                !PointsAgree(outerBend.ControlPoints[^1], outerWallFoot) ||
                !PointsAgree(innerBend.ControlPoints[0], innerWallFoot) ||
                !PointsAgree(innerBend.ControlPoints[^1], innerFloorEnd))
                return null;
            BSplineCurve[] boundary =
            [
                Line(outerFloor, outerFloorEnd),
                outerBend,
                Line(outerWallFoot, outerLip),
                Line(outerLip, innerLip),
                Line(innerLip, innerWallFoot),
                innerBend,
                Line(innerFloorEnd, innerFloor),
                Line(innerFloor, outerFloor),
            ];
            var solid = BrepPrimitives.CreateRotationalSweep(boundary, origin, axis, 360, tolerance: proof).WithTolerance(reach);
            return solid.IsManifoldSolid && IsValidCup(solid, (8, 13, 8, 11)) ? solid : null;
        }

        bool IsValidCup(Brep solid, (int Faces, int Edges, int Vertices, int Loops) topology) =>
            (solid._faces.Length, solid._edges.Length, solid._vertices.Length, solid._loops.Length) == topology &&
            solid.GetMaterialCensus() == (1, 0) &&
            solid.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid &&
            solid.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward;

        static BSplineCurve Line(Point3d start, Point3d end) => new LineSegment3d(start, end).ToBSplineCurve();
        static BSplineCurve CreateBend(Frame3d frame, double radius) =>
            new CircularArc3d(new(frame, radius), 0, Math.PI / 2).ToBSplineCurve();

        Point3d Section(double radius, double height) => origin.Along(axis, height).Along(frame.XAxis, radius);
        BSplineCurve Orbit(double radius, double height) =>
            new CircularArc3d(new(frame.Translate(axis.Scale(height)), radius), 0, Math.Tau).ToBSplineCurve();
        bool PointsAgree(Point3d a, Point3d b) => CurveGapQueries.TryBoundPointDistance(a, b, out var gap) && gap <= proof;

        ThickenedCupRim? FindRim(BrepFaceId first, BrepFaceId? second = null)
        {
            var matches = rims.Where(rim =>
            {
                var uses = GetRadialEdgeUses(rim.Edge);
                return second is { } peer
                    ? uses is [var a, var b] && (a.Face == first && b.Face == peer || a.Face == peer && b.Face == first)
                    : uses is [var one] && one.Face == first;
            }).ToArray();
            return matches is [var match] ? match : null;
        }

        bool IsSelfSeam(BrepEdgeId edge, BrepFaceId face) =>
            GetRadialEdgeUses(edge) is [var a, var b] && a.Face == face && b.Face == face && a.IsUpper != b.IsUpper;

        BrepTrim ReadBendSide(SurfaceBoundarySides side) => bendSides.Single(item => item.Side == side).Trim;

        bool MatchesRim(ThickenedCupRim rim, double radius, double height) =>
            Math.Abs(rim.Circle.Radius - radius) <= proof &&
            rim.Circle.Frame.ZAxis.Cross(axis).Length * radius <= proof &&
            PointsAgree(rim.Circle.Center, origin.Along(axis, height)) &&
            PointsAgree(GetVertex(rim.Vertex).Point, Section(radius, height));

        bool MatchesWall()
        {
            var surface = wallBand.Surface;
            var rise = top - minor;
            var weights = surface.Weights;
            for (var i = 0; i < surface.ControlPoints.Length; i += 2)
                if ((!weights.IsEmpty && weights[i] != weights[i + 1]) ||
                    !PointsAgree(surface.ControlPoints[i + 1], surface.ControlPoints[i].Along(axis, rise)))
                    return false;
            return true;
        }

        bool MatchesOutwardBend(Brep closure, BSplineCurve? quarter)
        {
            // The sweep of the lower outer quarter has radius >= major through its entire meridian.
            // A zero radius elsewhere on the complete torus does not affect this bounded patch.
            var bends = closure._faces.Where(face => face.Surface is { DegreeU: 2, DegreeV: 2 }).ToArray();
            return quarter is not null && bends is [var bendPatch] && MatchesBend(bendPatch.Surface, quarter);
        }

        bool MatchesBend(BSplineSurface surface, BSplineCurve arc)
        {
            if (surface is not { DegreeU: 2, DegreeV: 2, ControlPointCountU: 9, ControlPointCountV: 3 })
                return false;
            var expected = BSplineSurface.CreateRevolutionSector(arc, frame, new(0, 360)).Reparameterize(surface.ActiveSurfaceBounds);
            if (!surface.KnotsU.SequenceEqual(expected.KnotsU) || !surface.KnotsV.SequenceEqual(expected.KnotsV) ||
                !surface.Weights.SequenceEqual(expected.Weights))
                return false;
            // Positive equal weights and knot clocks bound the entire lower outer quarter, including the seams.
            for (var i = 0; i < surface.ControlPoints.Length; i++)
                if (!PointsAgree(surface.ControlPoints[i], expected.ControlPoints[i]))
                    return false;
            return true;
        }

        Vector3d RadialAt(BrepFaceId face)
        {
            var surface = GetFace(face).Surface;
            var uv = RegularUv(surface);
            var d = surface.Evaluate(uv.X, uv.Y).OffsetFrom(origin);
            return d.Subtract(axis.Scale(d.Dot(axis)));
        }

        Vector3d TubeAtBend()
        {
            var surface = bendFace.Surface;
            var uv = RegularUv(surface);
            var point = surface.Evaluate(uv.X, uv.Y);
            return RadialAt(bend).TryNormalizeDirection(out var radial)
                ? point.OffsetFrom(origin.Along(axis, minor).Along(radial, major))
                : default;
        }

        bool HasNormal(BrepFaceId face, Vector3d direction) =>
            direction.TryNormalizeDirection(out var expected) &&
            TryGetFaceNormalAtUv(ReadOutwardFaceUse(face), RegularUv(GetFace(face).Surface), out var actual) &&
            actual.Direction.Dot(expected) > .5 + 2 * actual.ErrorBound;

        static Point2d RegularUv(BSplineSurface surface)
        {
            var bounds = surface.ActiveSurfaceBounds;
            return new(bounds.U.Evaluate(.125), bounds.V.Evaluate(.5));
        }
    }

    private ThickenedCupRim? ReadThickenedCupRim(BrepEdgeId id, double proof, CancellationToken cancellationToken)
    {
        var edge = GetEdge(id);
        if (edge.StartVertex is not { } vertex || edge.EndVertex != vertex ||
            BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { Degree: 2, ControlPoints.Length: 9 } curve ||
            !curve.TryReadOffsetCircle(proof / 8, out var circle, out var sweep) || sweep != Math.Tau ||
            !HomogeneousBSplineCurve.MatchesConic(curve, circle.Frame, circle.Radius, circle.Radius))
            return null;
        var orbit = new CircularArc3d(circle, 0, Math.Tau).ToBSplineCurve();
        return curve.TryBoundCorrespondenceGap(edge.Interval, orbit, new(orbit.DomainStart, orbit.DomainEnd), out var gap,
            cancellationToken: cancellationToken) && gap <= proof ? new(id, vertex, circle, curve) : null;
    }

    private bool TryMatchThickenedCupRims(Brep closure, ThickenedCupRim hole, ThickenedCupRim lip, double proof,
        CancellationToken cancellationToken, out (BrepEdgeId Hole, BrepEdgeId Lip) matched)
    {
        matched = default;
        var free = Enumerable.Range(0, closure._edges.Length).Select(i => new BrepEdgeId(i))
            .Where(closure.IsLaminaEdge).ToArray();
        if (free is not [var a, var b])
            return false;
        if (Matches(hole, a) && Matches(lip, b))
            matched = (a, b);
        else if (Matches(hole, b) && Matches(lip, a))
            matched = (b, a);
        else
            return false;
        return true;

        bool Matches(ThickenedCupRim source, BrepEdgeId mate)
        {
            var old = GetEdge(source.Edge);
            var next = closure.GetEdge(mate);
            return next.StartVertex is { } start && next.EndVertex == start &&
                old.Interval == next.Interval &&
                BrepCurveGeometry.ReadExactAffineSpline(next.Curve, next.Interval) is { } curve &&
                source.Curve.TryBoundCorrespondenceGap(old.Interval, curve, next.Interval, out var gap,
                    cancellationToken: cancellationToken) && gap <= proof;
        }
    }

    private bool RetainsThickenedCupSource(Brep result, int[][] edgeOrigins, BrepEdgeId hole, BrepEdgeId lip)
    {
        for (var i = 0; i < _faces.Length; i++)
        {
            var source = _faces[i];
            var kept = result._faces[i];
            if (!ReferenceEquals(source.NurbsForm, kept.NurbsForm) || source.Loops.Length != kept.Loops.Length ||
                source.ModeledDomain != kept.ModeledDomain || source.Tolerance != kept.Tolerance ||
                source.MassAttribute != kept.MassAttribute || !ReferenceEquals(source.Plane, kept.Plane))
                return false;
            for (var j = 0; j < source.Loops.Length; j++)
            {
                var originalLoop = GetLoop(source.Loops[j]);
                var sewnLoop = result.GetLoop(kept.Loops[j]);
                if (originalLoop.TrimCount != sewnLoop.TrimCount)
                    return false;
                for (var k = 0; k < originalLoop.TrimCount; k++)
                    if (originalLoop.GetTrim(k) != sewnLoop.GetTrim(k))
                        return false;
            }
        }
        for (var i = 0; i < _edges.Length; i++)
        {
            var index = Array.FindIndex(edgeOrigins, origins => origins.Contains(i));
            if (index != i || !ReferenceEquals(_edges[i].Curve, result._edges[index].Curve) ||
                _edges[i].Interval != result._edges[index].Interval ||
                _edges[i].Tolerance != result._edges[index].Tolerance || _edges[i].MassAttribute != result._edges[index].MassAttribute ||
                !KeepsVertex(_edges[i].StartVertex, result._edges[index].StartVertex) ||
                !KeepsVertex(_edges[i].EndVertex, result._edges[index].EndVertex) ||
                edgeOrigins[index].Length != (i == hole.Index || i == lip.Index ? 2 : 1))
                return false;
        }
        return true;

        bool KeepsVertex(BrepVertexId? source, BrepVertexId? kept)
        {
            if (source is not { } first || kept is not { } second)
                return false;
            var a = GetVertex(first);
            var b = result.GetVertex(second);
            return a.Point == b.Point && a.Tolerance == b.Tolerance && a.MassAttribute == b.MassAttribute;
        }
    }
}
