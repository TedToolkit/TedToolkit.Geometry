// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend/blend_corner/support_ball.rs and the native chamfered-notch fixture.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private readonly record struct NotchBallEnd(BrepVertexId Vertex, BrepEdgeId First, BrepEdgeId Second, BrepFaceId Cap);
    private sealed record NotchBallSite(BrepEdgeId FloorBevel, BrepEdgeId FloorWall, BrepEdgeId Diagonal, BrepEdgeId Ellipse,
        BrepEdgeId LeftSeam, BrepEdgeId RightSeam, BrepEdgeId RoofExtension, BrepEdgeId UpperCircle, BrepFaceId Floor, BrepFaceId Bevel,
        BrepFaceId LeftWall, BrepFaceId RightWall, BrepFaceId Cylinder, BrepFaceId FarSide,
        NotchBallEnd LeftEnd, NotchBallEnd RightEnd, NotchBallEnd RoofEnd, BrepVertexId Tangent, BrepVertexId Corner,
        Frame3d Frame, double MajorBase, double RoofHeight, double Roundoff, BSplineCurve AngularCarrier);
    private sealed record NotchBallPatches(BSplineSurface FloorBevel, BSplineSurface FloorWall, BSplineSurface Diagonal,
        BSplineSurface Elliptic, BSplineSurface Torus, BSplineSurface Ball, CylinderFaceLabel FloorBevelLabel,
        CylinderFaceLabel FloorWallLabel, CylinderFaceLabel DiagonalLabel, TorusFaceLabel TorusLabel, BallPatchLabel BallLabel,
        BSplineCurve CylinderEllipticTrim, BSplineCurve CylinderTorusTrim);

    internal static bool TryRoundNotchSupportBall(Brep body, ReadOnlySpan<BrepEdgeRound> rounds, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? result)
    {
        result = null;
        token.ThrowIfCancellationRequested();
        if (rounds.Length != 4 || (body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length) != (11, 25, 16, 11))
            return false;
        var radius = rounds[0].Radius;
        if (!(radius > 8 * tolerance && double.IsFinite(radius)) || rounds[1].Radius != radius ||
            rounds[2].Radius != radius || rounds[3].Radius != radius)
            return false;
        try
        {
            var selected = new HashSet<BrepEdgeId>();
            foreach (var round in rounds)
                if (!selected.Add(round.Edge))
                    return false;
            return TryReadNotchBallSite(body, selected, radius, tolerance, token, out var site) &&
                TryBuildNotchBallPatches(body, site, radius, tolerance, token, out var patches) &&
                TryAssembleNotchBall(body, site, patches, tolerance, token, out result);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryReadNotchBallSite(Brep body, HashSet<BrepEdgeId> selected, double radius, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out NotchBallSite? site)
    {
        site = null;
        if (!body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0) || body.Shells.Length != 2)
            return false;
        var material = body.Shells.ToArray().Single(shell => !body.GetRegion(shell.Region).IsVoid);
        if (material.Faces.Length != body.Faces.Length || !material.WireEdges.IsEmpty)
            return false;

        var ellipse = selected.Single(id => body.GetEdge(id).CurveLabel is Ellipse3d);
        if (body.GetEdge(ellipse) is not { StartVertex: { } corner, EndVertex: { } tangent } ||
            body.GetRadialEdgeUses(ellipse) is not [var a, var b])
            return false;
        if (selected.Count(id => Incident(id, corner)) != 3)
            (corner, tangent) = (tangent, corner);
        if (selected.Count(id => Incident(id, corner)) != 3 || selected.Count(id => Incident(id, tangent)) != 2 ||
            Degree(corner) != 4 || Degree(tangent) != 3)
            return false;

        var (cylinder, bevel) = (a.Face, b.Face);
        if (body.GetFace(cylinder).SurfaceLabel is not CylinderFaceLabel)
            (cylinder, bevel) = (bevel, cylinder);
        var curved = body.GetFace(cylinder);
        if (curved.SurfaceLabel is not CylinderFaceLabel label || curved.Loops.Length != 1 ||
            !curved.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(label.Frame, label.Radius)) ||
            label.Radius - radius <= 8 * tolerance)
            return false;

        var diagonal = selected.Single(id => id != ellipse && Incident(id, tangent) && Owns(bevel, id));
        var floorBevel = selected.Single(id => id != ellipse && Incident(id, corner) && Owns(bevel, id));
        var floorWall = selected.Single(id => id != ellipse && id != diagonal && id != floorBevel);
        if (!Incident(floorWall, corner) || OtherOwner(diagonal, bevel) is not { } leftWall ||
            OtherOwner(floorBevel, bevel) is not { } floor || OtherOwner(floorWall, floor) is not { } rightWall ||
            new[] { cylinder, bevel, leftWall, floor, rightWall }.Distinct().Count() != 5)
            return false;

        var leftSeam = SharedAt(cylinder, leftWall, tangent);
        var rightSeam = SharedAt(cylinder, rightWall, corner);
        if (!TryReadNotchBallEnd(floorBevel, floor, bevel, corner, out var leftEnd) ||
            !TryReadNotchBallEnd(floorWall, floor, rightWall, corner, out var rightEnd) ||
            OtherVertex(diagonal, tangent) is not { } remote || Degree(remote) != 4 ||
            FindIncident(leftWall, remote, diagonal) is not { } roofWall ||
            FindIncident(bevel, remote, diagonal) is not { } roofBevel ||
            OtherOwner(roofWall, leftWall) is not { } roof || OtherOwner(roofBevel, bevel) is not { } side ||
            SharedAt(roof, side, remote) is not { } roofExtension || leftSeam is not { } seam1 || rightSeam is not { } seam2)
            return false;
        var roofEnd = new NotchBallEnd(remote, roofBevel, roofWall, roof);
        BrepVertexId[] retired = [leftEnd.Vertex, rightEnd.Vertex, roofEnd.Vertex, tangent, corner];
        if (retired.Distinct().Count() != retired.Length ||
            retired.Any(id => body.GetVertex(id).MassAttribute is not null))
            return false;

        foreach (var edge in selected)
        {
            token.ThrowIfCancellationRequested();
            if (body.GetEdge(edge) is not { MassAttribute: null, StartVertex: { } start, EndVertex: { } finish } ||
                body.GetEdgeConvexityAtVertex(edge, start, 1e-6) is not true ||
                body.GetEdgeConvexityAtVertex(edge, finish, 1e-6) is not true)
                return false;
        }
        if (body.GetEdge(roofExtension).MassAttribute is not null)
            return false;
        foreach (var faceId in new[] { floor, bevel, leftWall, rightWall, roof, side, leftEnd.Cap, rightEnd.Cap, cylinder })
            if (body.GetFace(faceId).MassAttribute is not null)
                return false;

        if (ReadPlane(floor) is not { } ground || ReadPlane(bevel) is not { } bevelFace ||
            ReadPlane(leftWall) is not { } xWall || ReadPlane(rightWall) is not { } yWall ||
            ReadPlane(roof) is not { } roofFace || ReadPlane(side) is not { } sideFace ||
            ReadPlane(leftEnd.Cap) is not { } farLeft || ReadPlane(rightEnd.Cap) is not { } farRight)
            return false;
        var x = xWall.Inward.Scale(-1);
        var y = yWall.Inward.Scale(-1);
        var z = ground.Inward;
        var centre = label.Frame.Origin.Along(z, ground.Chart.Frame.Origin.OffsetFrom(label.Frame.Origin).Dot(z));
        var R = label.Radius;
        var origin = centre.Along(x, -R).Along(y, -R);
        if (x.Cross(y).Subtract(z).Length > AngularRoundoff || label.Frame.ZAxis.Cross(z).Length > AngularRoundoff ||
            !Frame3d.TryCreateOrthonormal(origin, x, y, out var frame) ||
            !z.Subtract(y).TryNormalizeDirection(out var bevelNormal) ||
            bevelNormal.Subtract(bevelFace.Inward).Length > AngularRoundoff ||
            roofFace.Inward.Subtract(z).Length > AngularRoundoff || sideFace.Inward.Add(y).Length > AngularRoundoff ||
            farLeft.Inward.Subtract(x).Length > AngularRoundoff || farRight.Inward.Add(x).Length > AngularRoundoff)
            return false;

        var scale = Math.Max(1, body.Vertices.ToArray().Max(v => Math.Max(v.Point.MaximumMagnitude, v.Point.OffsetFrom(origin).Length)));
        var roundoff = scale * CertifiedGeometry.Gamma(256);
        if (!(roundoff <= Math.Min(body.Tolerance, tolerance) / 16))
            return false;
        var left = frame.ToLocal(body.GetVertex(leftEnd.Vertex).Point);
        var right = frame.ToLocal(body.GetVertex(rightEnd.Vertex).Point);
        var end = frame.ToLocal(body.GetVertex(remote).Point);
        var room = 8 * tolerance;
        if (!Near(left, new(left.X, 0, 0), roundoff) || !Near(right, new(right.X, 0, 0), roundoff) ||
            !Near(end, new(0, end.Z, end.Z), roundoff) ||
            !At(corner, new(R, 0, 0)) || !At(tangent, new(0, R, R)) ||
            !At(OtherVertex(seam1, tangent), new(0, R, end.Z)) || !At(OtherVertex(seam2, corner), new(R, 0, end.Z)) ||
            !(left.X < -radius - room && right.X - R > room && end.Z - R - Math.Sqrt(2) * radius > room) ||
            !At(OtherVertex(roofExtension, remote), new(right.X, end.Z, end.Z)))
            return false;

        var changedFaces = new HashSet<BrepFaceId> { floor, bevel, leftWall, rightWall, roof, side, leftEnd.Cap, rightEnd.Cap, cylinder };
        if (changedFaces.Count != 9)
            return false;
        for (var i = 0; i < body.Faces.Length; i++)
        {
            var id = new BrepFaceId(i);
            if (changedFaces.Contains(id))
                continue;
            if (ReadPlane(id) is not { } plane)
                return false;
            // These polygons are bounded by actual line segments, so the
            // corner inequalities also bound the entire trimmed face.
            foreach (var use in plane.Uses)
                if (body.GetEdge(use.Edge) is not { StartVertex: { } start, EndVertex: { } finish } edge ||
                    !FollowsBoxSegment(edge, body.GetVertex(start).Point, body.GetVertex(finish).Point, roundoff))
                    return false;
            var polygon = Array.ConvertAll(plane.Corners, frame.ToLocal);
            if (!polygon.All(p => p.Y < -radius - room) && !polygon.All(p => p.Z > end.Z + room))
                return false;
        }

        // The carrier is the actual upper edge of the previously published exact chord.
        // Prove its full ruled chart before deriving any closed-form pcurve on that chart.
        var net = curved.Surface;
        var weight = Math.Sqrt(.5);
        var upperCircle = body.GetFaceEdgeIds(cylinder).Single(id => body.GetEdge(id).CurveLabel is Circle3d);
        var upper = net.CreateIsoCurveAtU(1);
        if (body.GetEdge(upperCircle) is not { Curve: BSplineCurve upperEdge, Interval.Min: 0, Interval.Max: 1 } ||
            !upper.TryBoundCorrespondenceGap(new(0, 1), upperEdge, new(0, 1), out var upperGap, cancellationToken: token) ||
            upperGap > tolerance || net.DegreeU != 1 || net.DegreeV != 2 || net.ControlPointCountU != 2 || net.ControlPointCountV != 3 ||
            !net.KnotsU.SequenceEqual([0, 0, 1, 1]) || !net.KnotsV.SequenceEqual([0, 0, 0, 1, 1, 1]) ||
            !net.Weights.SequenceEqual([1, weight, 1, 1, weight, 1]))
            return false;
        Point3d[] chart = [new(0, R, R), default, new(R, 0, 0), new(0, R, end.Z), new(0, 0, end.Z), new(R, 0, end.Z)];
        for (var i = 0; i < chart.Length; i++)
            if (!Near(net.ControlPoints[i], frame.ToWorld(chart[i]), roundoff))
                return false;

        for (var i = 0; i < body.Edges.Length; i++)
            if (!HasCertifiedTwoOwnerTrims(body, new(i), tolerance, requireSameClock: false, token))
                return false;
        if (!body.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !body.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        site = new(floorBevel, floorWall, diagonal, ellipse, seam1, seam2, roofExtension, upperCircle, floor, bevel, leftWall, rightWall,
            cylinder, side, leftEnd, rightEnd, roofEnd, tangent, corner, frame, R, end.Z, roundoff, upper);
        return true;

        bool At(BrepVertexId? id, Point3d local) =>
            id is { } vertex && Near(body.GetVertex(vertex).Point, frame.ToWorld(local), roundoff);
        bool Incident(BrepEdgeId id, BrepVertexId vertex) => OtherVertex(id, vertex) is not null;
        int Degree(BrepVertexId vertex) => body.Edges.ToArray().Count(edge => edge.StartVertex == vertex || edge.EndVertex == vertex);
        bool Owns(BrepFaceId owner, BrepEdgeId edge) => body.GetRadialEdgeUses(edge).ToArray().Any(use => use.Face == owner);
        BrepVertexId? OtherVertex(BrepEdgeId id, BrepVertexId at)
        {
            var edge = body.GetEdge(id);
            return edge.StartVertex == at ? edge.EndVertex : edge.EndVertex == at ? edge.StartVertex : null;
        }
        BrepFaceId? OtherOwner(BrepEdgeId id, BrepFaceId owner) =>
            body.GetRadialEdgeUses(id) is [var first, var second] && first.Face != second.Face
                ? first.Face == owner ? second.Face : second.Face == owner ? first.Face : null
                : null;
        BrepEdgeId? FindIncident(BrepFaceId face, BrepVertexId at, BrepEdgeId skip)
        {
            var candidates = body.GetFaceEdgeIds(face).Where(id => id != skip && Incident(id, at)).ToArray();
            return candidates is [var found] ? found : null;
        }
        BrepEdgeId? SharedAt(BrepFaceId first, BrepFaceId second, BrepVertexId at)
        {
            var candidates = body.GetFaceEdgeIds(first).Where(id => Incident(id, at) && Owns(second, id)).ToArray();
            return candidates is [var found] ? found : null;
        }
        PlanarTaperFace? ReadPlane(BrepFaceId face)
        {
            var side = material.Faces.ToArray().Single(use => use.Face == face);
            var authored = body.GetFace(face);
            return authored is { Plane: not null, SurfaceLabel: null, ProceduralBlend: null, ProceduralSweep: null,
                DraftedSurface: null, ScrewSweepDefinition: null } &&
                TryReadPlanarRoundFace(body, side, tolerance, out var planar) ? planar : null;
        }
        bool TryReadNotchBallEnd(BrepEdgeId guide, BrepFaceId first, BrepFaceId second, BrepVertexId central, out NotchBallEnd end)
        {
            end = default;
            if (OtherVertex(guide, central) is not { } at || Degree(at) != 3 ||
                FindIncident(first, at, guide) is not { } firstLeg || FindIncident(second, at, guide) is not { } secondLeg ||
                OtherOwner(firstLeg, first) is not { } cap || OtherOwner(secondLeg, second) != cap)
                return false;
            end = new(at, firstLeg, secondLeg, cap);
            return true;
        }
    }

    private static bool TryBuildNotchBallPatches(Brep body, NotchBallSite site, double radius, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out NotchBallPatches? patches)
    {
        patches = null;
        var R = site.MajorBase;
        var major = R + radius;
        var q = (Math.Sqrt(2) - 1) * radius;
        var square = (major - R - q) * (major + R + q);
        if (!(square > 0 && double.IsFinite(square)))
            return false;
        var s = Math.Sqrt(square);
        var h = Math.Sqrt(.5);
        var dirH = new Vector3d(0, h, -h);
        var dirG = new Vector3d(0, 0, -1);
        var dirY = new Vector3d(s / major, (R + q) / major, 0);
        var centre = new Point3d(R - s, -q, radius);
        var centreWorld = site.Frame.ToWorld(centre);
        var cylinderFoot = centre.Along(dirY, radius);
        var floorFoot = centre.Along(dirG, radius);
        var bevelFoot = centre.Along(dirH, radius);
        var seamFloor = new Point3d(R, -radius, 0);
        var seamWall = new Point3d(R, 0, radius);
        var otherWall = new Point3d(0, R, R + Math.Sqrt(2) * radius);
        if (!Contact(site.Cylinder, cylinderFoot) || !Contact(site.Floor, floorFoot) ||
            !Contact(site.Bevel, bevelFoot) || !Contact(site.Floor, seamFloor) ||
            !CertifyNotchBallSeam(body, site, site.RightSeam, seamWall, tolerance, token) ||
            !CertifyNotchBallSeam(body, site, site.LeftSeam, otherWall, tolerance, token) ||
            body.ClosestPointOnEdge(site.UpperCircle, site.Frame.ToWorld(new Point3d(cylinderFoot.X, cylinderFoot.Y, site.RoofHeight)), 0) is not
                { EdgeParameter: { } corner, Distance: var reach } ||
            !(corner > 0 && corner < 1 && reach <= site.Roundoff))
            return false;

        var firstAzimuth = site.AngularCarrier.Extract(new(0, corner));
        var lastAzimuth = site.AngularCarrier.Extract(new(corner, 1));
        if (!BSplineSurface.TryCreateSphericalTriangle(centreWorld, radius, WorldVector(dirH), WorldVector(dirG), WorldVector(dirY),
                out var ball))
            return false;

        var elliptic = CreateNotchEllipticBand(site, radius, firstAzimuth);
        var sphereSection = ball.CreateIsoCurveAtU(1);
        if (!elliptic.CreateIsoCurveAtU(corner).TryBoundCorrespondenceGap(new(0, 1), sphereSection, new(0, 1), out var ballGap,
                cancellationToken: token) || ballGap > tolerance)
            return false;
        var torusOrigin = new Point3d(R, R, radius);
        var torus = CreateNotchBallTorus(site, lastAzimuth, ball.CreateIsoCurveAtV(1), torusOrigin, dirY);
        var torusFrame = site.Frame.Translate(site.Frame.ToWorld(torusOrigin).OffsetFrom(site.Frame.Origin));
        var torusLabel = new TorusFaceLabel(torusFrame, major, radius, 0);
        if (!torus.LiesOnAnalyticSupport(new TorusSurface3d(torusFrame, major, radius)))
            return false;

        var ellipseStart = elliptic.CreateIsoCurveAtU(0);
        var floorEnd = ball.CreateIsoCurveAtU(0);
        var wallStart = torus.CreateIsoCurveAtU(1);
        var left = site.Frame.ToLocal(body.GetVertex(site.LeftEnd.Vertex).Point).X;
        var right = site.Frame.ToLocal(body.GetVertex(site.RightEnd.Vertex).Point).X;
        var floorBevel = CreateNotchStraightBand(Project(floorEnd, p => new(left, p.Y, p.Z)), floorEnd);
        var floorWall = CreateNotchStraightBand(wallStart, Project(wallStart, p => new(right, p.Y, p.Z)));
        var diagonal = CreateNotchStraightBand(ellipseStart, Project(ellipseStart, p =>
            new(p.X, p.Y + site.RoofHeight - p.Z, site.RoofHeight)));
        if (!CertifyNotchBallRoof(body, site, diagonal.CreateIsoCurveAtU(1), radius, tolerance, token))
            return false;
        var seamBall = new Point3d(-radius, R, R + Math.Sqrt(2) * radius);
        var wallBall = new Point3d(R, -radius, radius);
        if (CylinderLabel(floorBevel, centre, new(1, 0, 0), dirH) is not { } floorBevelLabel ||
            CylinderLabel(floorWall, wallBall, new(1, 0, 0), dirG) is not { } floorWallLabel ||
            CylinderLabel(diagonal, seamBall, new(0, h, h), dirH) is not { } diagonalLabel)
            return false;

        var trimRound = CreateNotchCylinderRailTrim(site, firstAzimuth, radius, onTorus: false);
        var trimTorus = CreateNotchCylinderRailTrim(site, lastAzimuth, radius, onTorus: true);
        patches = new(floorBevel, floorWall, diagonal, elliptic, torus, ball, floorBevelLabel, floorWallLabel,
            diagonalLabel, torusLabel, new BallPatchLabel(centreWorld, radius), trimRound, trimTorus);
        return true;

        Vector3d WorldVector(Vector3d vector) =>
            site.Frame.XAxis.Scale(vector.X).Add(site.Frame.YAxis.Scale(vector.Y)).Add(site.Frame.ZAxis.Scale(vector.Z));

        bool Contact(BrepFaceId id, Point3d local)
        {
            token.ThrowIfCancellationRequested();
            return body.TryGetFaceParametersAtPoint(id, site.Frame.ToWorld(local), tolerance, out var uv) &&
                body.ClassifyFaceUv(id, uv, tolerance).Location == BrepFacePointLocation.Interior;
        }

        BSplineCurve Project(BSplineCurve curve, Func<Point3d, Point3d> project)
        {
            var points = Array.ConvertAll(curve.ControlPoints.ToArray(), p => site.Frame.ToWorld(project(site.Frame.ToLocal(p))));
            return new(curve.Degree, points, curve.Knots, curve.Weights);
        }

        CylinderFaceLabel? CylinderLabel(BSplineSurface form, Point3d point, Vector3d axis, Vector3d radial)
        {
            if (!Frame3d.TryCreateOrthonormal(site.Frame.ToWorld(point), WorldVector(radial), WorldVector(axis.Cross(radial)), out var frame))
                return null;
            return form.LiesOnAnalyticSupport(new CylinderSurface3d(frame, radius)) ? new(frame, radius) : null;
        }
    }

    private static bool CertifyNotchBallRoof(Brep body, NotchBallSite site, BSplineCurve section, double radius, double tolerance,
        CancellationToken token)
    {
        var height = site.RoofHeight;
        var wall = new Point3d(0, height - Math.Sqrt(2) * radius, height);
        var bevel = new Point3d(-radius, height, height);
        if (!Near(section.Evaluate(section.DomainStart), site.Frame.ToWorld(bevel), site.Roundoff) ||
            !Near(section.Evaluate(section.DomainEnd, SplineKnotSide.Left), site.Frame.ToWorld(wall), site.Roundoff))
            return false;
        foreach (var vertex in section.ControlPoints)
        {
            var p = site.Frame.ToLocal(vertex);
            if (!(Math.Abs(p.Z - height) <= site.Roundoff && p.X <= site.Roundoff &&
                  p.X >= -radius - site.Roundoff && p.Y >= wall.Y - site.Roundoff && p.Y <= height + site.Roundoff))
                return false;
        }

        // The section's positive rational weights keep its interior on the
        // roof side of the outside wall. Each untouched roof boundary
        // lies wholly in positive x or strictly before the wall foot in y.
        foreach (var id in body.GetFaceEdgeIds(site.RoofEnd.Cap))
        {
            token.ThrowIfCancellationRequested();
            if (id == site.RoofExtension || id == site.RoofEnd.Second)
                continue;
            var curve = BrepCurveGeometry.ToBoundedSpline(body.GetEdge(id), 0);
            var beyondX = true;
            var beforeY = true;
            foreach (var point in curve.ControlPoints)
            {
                var p = site.Frame.ToLocal(point);
                beyondX &= p.X > 8 * tolerance;
                beforeY &= p.Y < wall.Y - 8 * tolerance;
            }
            if (!(beyondX || beforeY))
                return false;
        }
        return true;
    }

    private static bool CertifyNotchBallSeam(Brep body, NotchBallSite site, BrepEdgeId seam, Point3d local, double tolerance,
        CancellationToken token)
    {
        token.ThrowIfCancellationRequested();
        var edge = body.GetEdge(seam);
        if (body.GetRadialEdgeUses(seam) is not [var a, var b] ||
            body.ClosestPointOnEdge(seam, site.Frame.ToWorld(local), 0) is not { EdgeParameter: { } station, Distance: var gap } ||
            !(edge.Interval.Min < station && station < edge.Interval.Max && gap <= site.Roundoff))
            return false;
        var material = body.Shells.ToArray().Single(shell => !body.GetRegion(shell.Region).IsVoid).Faces.ToArray();
        return Read(a, out var first) && Read(b, out var second) &&
            first.Direction.Subtract(second.Direction).Length + first.ErrorBound + second.ErrorBound <= 1e-8;

        bool Read(BrepEdgeUseReference use, out CertifiedSurfaceNormal normal)
        {
            normal = default;
            var side = material.Single(item => item.Face == use.Face);
            if (!body.TryGetEdgeUseFaceFrame(use, station, side, out var frame) ||
                body.ClassifyFaceUv(use.Face, frame.SurfaceParameters, tolerance) is not { Location: BrepFacePointLocation.Edge, Edge: var id } ||
                id != seam)
                return false;
            normal = frame.Normal;
            return true;
        }
    }

    private static BSplineSurface CreateNotchStraightBand(BSplineCurve first, BSplineCurve last) =>
        new(1, first.Degree, [.. first.ControlPoints, .. last.ControlPoints], [0, 0, 1, 1], first.Knots,
            [.. first.Weights, .. last.Weights]);

    private static (Vector3d[] Numerators, double[] Weights) ReadNotchAzimuth(NotchBallSite site, BSplineCurve azimuth)
    {
        var R = site.MajorBase;
        var weights = azimuth.Weights.ToArray();
        var values = azimuth.ControlPoints.ToArray();
        var rays = new Vector3d[values.Length];
        for (var i = 0; i < values.Length; i++)
        {
            var p = site.Frame.ToLocal(values[i]);
            rays[i] = new Vector3d((R - p.X) / R, (R - p.Y) / R, 0).Scale(weights[i]);
        }
        return (rays, weights);
    }

    private static BSplineSurface CreateNotchEllipticBand(NotchBallSite site, double radius, BSplineCurve azimuth)
    {
        var R = site.MajorBase;
        var major = R + radius;
        var (ray, clock) = ReadNotchAzimuth(site, azimuth);
        var h = Math.Sqrt(.5);
        var plane = new Vector3d(0, h, -h);
        var centre = new Vector3d[3];
        var nums = new Vector3d[9];
        var dens = new double[9];
        for (var i = 0; i < 3; i++)
        {
            var dot = plane.Dot(ray[i]);
            centre[i] = new(R * clock[i] - major * ray[i].X, R * clock[i] - major * ray[i].Y,
                (R + Math.Sqrt(2) * radius) * clock[i] - major * ray[i].Y);
            var along = plane.Scale(clock[i] + dot);
            nums[3 * i] = along;
            nums[3 * i + 1] = along.Add(ray[i].Subtract(plane.Scale(dot)));
            nums[3 * i + 2] = ray[i].Scale(2);
            dens[3 * i] = dens[3 * i + 1] = clock[i] + dot;
            dens[3 * i + 2] = 2 * clock[i];
        }

        // Inverse stereographic projection gives exact circular sections at
        // each azimuth. Multiplication by the homogeneous centre line keeps
        // both the inherited azimuth clock and the section clock on the ball.
        Span<Point3d> points = stackalloc Point3d[15];
        Span<double> weights = stackalloc double[15];
        Span<double> products = stackalloc double[3];
        for (var u = 0; u <= 4; u++)
        {
            var first = SplineControlNet.FillProductWeights(2, 2, u, products, out var count);
            for (var v = 0; v <= 2; v++)
            {
                var sum = default(Vector3d);
                var weight = 0d;
                for (var l = 0; l < count; l++)
                {
                    var i = first + l;
                    var j = 3 * (u - i) + v;
                    sum = sum.Add(centre[i].Scale(dens[j]).Add(nums[j].Scale(radius * clock[i])).Scale(products[l]));
                    weight += products[l] * clock[i] * dens[j];
                }
                if (!(weight > 0 && double.IsFinite(weight)))
                    throw new ArithmeticException("The notch envelope requires positive homogeneous weights.");
                points[3 * u + v] = site.Frame.ToWorld(sum.Divide(weight).AsPoint());
                weights[3 * u + v] = weight;
            }
        }
        var a = azimuth.DomainStart;
        var b = azimuth.DomainEnd;
        return new(4, 2, points, [a, a, a, a, a, b, b, b, b, b], [0, 0, 0, 1, 1, 1], weights);
    }

    private static BSplineSurface CreateNotchBallTorus(NotchBallSite site, BSplineCurve azimuth, BSplineCurve section,
        Point3d centre, Vector3d initialRay)
    {
        var (ray, clock) = ReadNotchAzimuth(site, azimuth);
        var columnCount = section.ControlPoints.Length;
        var points = new Point3d[3 * columnCount];
        var weights = new double[points.Length];
        for (var i = 0; i < 3; i++)
        {
            var polar = ray[i].Divide(clock[i]);
            var cosine = initialRay.Dot(polar);
            var sine = initialRay.Cross(polar).Z;
            for (var j = 0; j < columnCount; j++)
            {
                var p = site.Frame.ToLocal(section.ControlPoints[j]).OffsetFrom(centre);
                points[i * columnCount + j] = site.Frame.ToWorld(new Point3d(
                    centre.X + cosine * p.X - sine * p.Y, centre.Y + sine * p.X + cosine * p.Y, centre.Z + p.Z));
                weights[i * columnCount + j] = clock[i] * section.Weights[j];
            }
        }
        return new(2, section.Degree, points, azimuth.Knots, section.Knots, weights);
    }

    private static BSplineCurve CreateNotchCylinderRailTrim(NotchBallSite site, BSplineCurve azimuth, double radius, bool onTorus)
    {
        var R = site.MajorBase;
        var H = site.RoofHeight;
        var (ray, clock) = ReadNotchAzimuth(site, azimuth);
        Span<double> numerator = stackalloc double[3];
        Span<double> denominator = stackalloc double[3];
        for (var i = 0; i < 3; i++)
        {
            denominator[i] = (H - R) * clock[i] + R * ray[i].Y;
            numerator[i] = onTorus ? (radius - R) * clock[i] + R * ray[i].Y :
                radius * (Math.Sqrt(2) * clock[i] - ray[i].Y);
        }

        // The old ruled cylinder uses height fraction U and the inherited
        // azimuth V. Multiply V by the same denominator before dehomogenizing.
        Span<Point3d> points = stackalloc Point3d[4];
        Span<double> weights = stackalloc double[4];
        Span<double> products = stackalloc double[2];
        var a = azimuth.DomainStart;
        var b = azimuth.DomainEnd;
        for (var i = 0; i <= 3; i++)
        {
            var first = SplineControlNet.FillProductWeights(1, 2, i, products, out var count);
            var x = 0d;
            var y = 0d;
            var w = 0d;
            for (var l = 0; l < count; l++)
            {
                var j = first + l;
                var k = i - j;
                x += products[l] * numerator[k];
                y += products[l] * denominator[k] * (j == 0 ? a : b);
                w += products[l] * denominator[k];
            }
            if (!(w > 0 && double.IsFinite(w)))
                throw new ArithmeticException("The original chord cylinder requires a positive longitudinal extent.");
            points[i] = new(x / w, y / w, 0);
            weights[i] = w;
        }
        return new(3, points, [a, a, a, a, b, b, b, b], weights);
    }
}
