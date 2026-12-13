// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the tangent cylindrical sheet bend in SolidCore's offset/offset_executive/p2.rs and its #13704 regression.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryThickenCylindricalBendSheet(double thickness, bool symmetric, double? tolerance,
        CancellationToken cancellationToken, bool trackLineage, out BendSheetLineage? lineage)
    {
        lineage = null;
        if ((_faces.Length, _edges.Length, _vertices.Length, _shells.Length) != (3, 10, 8, 1))
            return null;
        var reach = tolerance ?? (Tolerance > 0 ? Tolerance : DefaultTolerance);
        var width = Math.Abs(thickness);
        if (!(reach > 0 && double.IsFinite(reach)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (!(width <= 1e6 && width >= 2 * reach))
            throw new ArgumentOutOfRangeException(nameof(thickness));
        cancellationToken.ThrowIfCancellationRequested();

        var shell = _shells[0];
        var sides = shell.Faces.ToArray();
        if (shell.Vertex is not null || !shell.WireEdges.IsEmpty || !GetRegion(shell.Region).IsExterior ||
            sides.Length != 6 || sides.Distinct().Count() != 6 ||
            !Enumerable.Range(0, 3).All(i => sides.Contains(new(new(i), false)) && sides.Contains(new(new(i), true))) ||
            _vertices.Any(vertex => vertex.MassAttribute is not null) || _edges.Any(edge => edge.MassAttribute is not null) ||
            _faces.Any(face => face is not { Loops.Length: 1, MassAttribute: null, ProceduralBlend: null,
                ProceduralSweep: null, DraftedSurface: null, NativeScrewProvenance: null } ||
                face.ScrewSweepDefinition is not null || face.SurfaceLabel is not null))
            return null;

        var proof = Math.Min(reach, Tolerance) / 64;
        if (!(proof > 0) || !CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return null;
        var rails = new List<BrepEdgeId>(2);
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = new BrepEdgeId(i);
            var edge = GetEdge(id);
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end || start == end ||
                !TryBoundEdgeTrimGap(id, proof, out _, cancellationToken))
                return null;
            var uses = GetRadialEdgeUses(id);
            if (uses.Length == 1)
                continue;
            if (uses is not [var first, var second] || first.Face == second.Face || first.IsUpper == second.IsUpper ||
                !IsAffineBooleanEdge(edge.Curve))
                return null;
            rails.Add(id);
        }
        if (rails is not [var firstRail, var secondRail])
            return null;
        var owners = GetRadialEdgeUses(firstRail).ToArray().Select(use => use.Face).ToArray();
        var otherOwners = GetRadialEdgeUses(secondRail).ToArray().Select(use => use.Face).ToArray();
        if (owners.Intersect(otherOwners).ToArray() is not [var bend])
            return null;
        var firstLeg = owners.Single(id => id != bend);
        var secondLeg = otherOwners.Single(id => id != bend);

        var firstEdge = GetEdge(firstRail);
        var near0 = firstEdge.StartVertex!.Value;
        var far0 = firstEdge.EndVertex!.Value;
        var j0 = GetVertex(near0).Point;
        var k0 = GetVertex(far0).Point;
        var step = k0.OffsetFrom(j0);
        if (!step.TryGetLengthAndDirection(out var length, out var axis) || !(length > 32 * proof))
            return null;
        var secondEdge = GetEdge(secondRail);
        var near1 = secondEdge.StartVertex!.Value;
        var far1 = secondEdge.EndVertex!.Value;
        if (GetVertex(near1).Point.GetSignedProjection(j0, axis) > GetVertex(far1).Point.GetSignedProjection(j0, axis))
            (near1, far1) = (far1, near1);
        var j1 = GetVertex(near1).Point;
        var k1 = GetVertex(far1).Point;
        if (!OrthogonalSheetPointsAgree(k1, j1.Along(step, 1), proof) ||
            !(Math.Abs(j1.OffsetFrom(j0).Dot(axis)) <= proof))
            return null;

        var bendFace = GetFace(bend);
        var faceEdges = GetFaceEdgeIds(bend);
        if (faceEdges.Length != 4 || !faceEdges.Contains(firstRail) || !faceEdges.Contains(secondRail) ||
            !TryReadEndProfile(faceEdges, near0, near1, out var arc) ||
            !TryReadEndProfile(faceEdges, far0, far1, out var farArc) ||
            !arc.TryReadOffsetCircle(proof, out var circle, out var sweep) ||
            !HomogeneousBSplineCurve.TryMeasureConicSweep(arc, circle.Frame, circle.Radius, circle.Radius, out var wholeSweep) ||
            !(Math.Abs(sweep - Math.PI / 2) * circle.Radius <= proof &&
                Math.Abs(wholeSweep - Math.PI / 2) * circle.Radius <= proof))
            return null;
        var scale = Math.Max(width, Math.Max(length, circle.Radius));
        if (!(circle.Radius > 32 * proof && circle.Frame.ZAxis.Cross(axis).Length * scale <= proof) ||
            !Frame3d.TryCreateFromStep(circle.Center, axis, j0.OffsetFrom(circle.Center), out var cylinderFrame) ||
            !bendFace.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(cylinderFrame, circle.Radius)) ||
            !IsRuledBend(bendFace, step, proof))
            return null;
        var translatedArc = TranslateSection(arc, step);
        if (!translatedArc.TryBoundCorrespondenceGap(new(translatedArc.DomainStart, translatedArc.DomainEnd),
                farArc, new(farArc.DomainStart, farArc.DomainEnd), out var farGap, cancellationToken: cancellationToken) || farGap > proof)
            return null;
        if (!ReadLeg(firstLeg, firstRail, near0, far0, j0, k0, out var a, out var firstLine) ||
            !ReadLeg(secondLeg, secondRail, near1, far1, j1, k1, out var b, out var secondLine))
            return null;

        var radial0 = j0.OffsetFrom(circle.Center).Divide(circle.Radius);
        var radial1 = j1.OffsetFrom(circle.Center).Divide(circle.Radius);
        var arcNormal = circle.Frame.ZAxis;
        scale = Math.Max(scale, Math.Max(a.Width, b.Width));
        if (!Agrees(a.Along, arcNormal.Cross(radial0).Scale(-1)) || !Agrees(b.Along, arcNormal.Cross(radial1)))
            return null;
        var domain = bendFace.Surface.ActiveSurfaceBounds;
        var u = .5 * (domain.U.Min + domain.U.Max);
        var v = .5 * (domain.V.Min + domain.V.Max);
        if (!bendFace.Surface.TryEvaluateNormal(u, v, out var normal))
            return null;
        var mid = bendFace.Surface.Evaluate(u, v).OffsetFrom(circle.Center);
        if (!mid.Subtract(axis.Scale(mid.Dot(axis))).TryNormalizeDirection(out var radial))
            return null;
        var bendDirection = OrientedNormal(bend, normal);
        var sense = Math.CopySign(1, bendDirection.Dot(radial));
        if (!Agrees(bendDirection, radial.Scale(sense)) ||
            !Agrees(OrientedNormal(firstLeg, a.Normal), radial0.Scale(sense)) ||
            !Agrees(OrientedNormal(secondLeg, b.Normal), radial1.Scale(sense)))
            return null;
        var radialOffset = thickness * sense;
        var firstShift = symmetric ? -.5 * radialOffset : 0;
        var lastShift = symmetric ? .5 * radialOffset : radialOffset;
        var firstRadius = circle.Radius + firstShift;
        var lastRadius = circle.Radius + lastShift;
        if (!symmetric && radialOffset < 0 && lastRadius < reach)
            throw new BrepOffsetRadiusCollapseException(bend, thickness, circle.Radius);
        // In this branch the back offset grows the bend. The following shell reduces the
        // intermediate radius by the full thickness and names that radius on collapse.
        if (symmetric && radialOffset < 0 && firstRadius + radialOffset < proof)
            throw new BrepOffsetRadiusCollapseException(bend, thickness, firstRadius);
        if (symmetric && Math.Min(firstRadius, lastRadius) <= reach)
            return null;
        if (!(Math.Min(firstRadius, lastRadius) > 16 * proof && double.IsFinite(Math.Max(firstRadius, lastRadius))))
            throw new InvalidOperationException("The offset bend cannot be resolved within the geometry tolerance.");

        var firstSkin = MakeSection(firstShift, firstRadius);
        var lastSkin = MakeSection(lastShift, lastRadius);
        BSplineCurve[] profile =
        [
            firstSkin.First, firstSkin.Arc, firstSkin.Last,
            new LineSegment3d(firstSkin.Last.ControlPoints[^1], lastSkin.Last.ControlPoints[^1]).ToBSplineCurve(),
            lastSkin.Last.Reverse(), lastSkin.Arc.Reverse(), lastSkin.First.Reverse(),
            new LineSegment3d(lastSkin.First.ControlPoints[0], firstSkin.First.ControlPoints[0]).ToBSplineCurve(),
        ];
        var result = BrepPrimitives.CreateLinearSweep(profile, axis, length, tolerance: reach).WithTolerance(reach);
        if (!result.IsManifoldSolid || result.GetMaterialCensus() != (1, 0) ||
            !result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
            !result.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward ||
            MatchSkin(firstShift, firstRadius) is not { } firstMap)
            throw new InvalidOperationException("The thickened bend cannot retain its source boundary in an outward solid.");
        var lastMap = MatchSkin(lastShift, lastRadius);
        var matched = lastMap is null ? null : ReadBendSheetLineage(result, firstMap, lastMap);
        if (matched is null)
        {
            if (symmetric || trackLineage)
                throw new NotSupportedException("The thickened bend's two skins could not be matched to their source geometry.");
            return result;
        }
        if (trackLineage)
            lineage = matched;
        return result.PromoteBendSheetWalls(matched, proof, cancellationToken);

        (BSplineCurve First, BSplineCurve Arc, BSplineCurve Last) MakeSection(double shift, double radius) =>
            shift == 0 ? (firstLine, arc, secondLine) : (TranslateSection(firstLine, radial0.Scale(shift)),
                ScaleBendSection(arc, circle.Center, radius / circle.Radius), TranslateSection(secondLine, radial1.Scale(shift)));

        BendSheetSkin? MatchSkin(double shift, double radius)
        {
            if (shift == 0)
                return MatchBendSheetSkin(result, id => GetVertex(id).Point, id => GetEdge(id), proof, cancellationToken);
            var firstIds = GetFaceEdgeIds(firstLeg);
            var lastIds = GetFaceEdgeIds(secondLeg);
            var firstVertices = firstIds.SelectMany(id => new[] { GetEdge(id).StartVertex!.Value, GetEdge(id).EndVertex!.Value }).ToHashSet();
            return MatchBendSheetSkin(result, id => GetVertex(id).Point.Along(firstVertices.Contains(id) ? radial0 : radial1, shift),
                ExpectedEdge, proof, cancellationToken);

            BrepEdge? ExpectedEdge(BrepEdgeId id)
            {
                var edge = GetEdge(id);
                if (firstIds.Contains(id) || lastIds.Contains(id))
                {
                    var direction = firstIds.Contains(id) ? radial0 : radial1;
                    return edge with { Curve = MapCurve(edge.Curve, Transform3d.Identity.Translate(direction.Scale(shift))) };
                }
                if (BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } section)
                    return null;
                var center = edge.StartVertex == near0 || edge.StartVertex == near1 ? circle.Center : circle.Center.Along(step, 1);
                return edge with { Curve = ScaleBendSection(section, center, radius / circle.Radius) };
            }
        }

        bool ReadLeg(BrepFaceId id, BrepEdgeId rail, BrepVertexId near, BrepVertexId far,
            Point3d p, Point3d q, out OrthogonalStrip strip, out BSplineCurve profileLine)
        {
            profileLine = null!;
            strip = default;
            var face = GetFace(id);
            var legEdges = GetFaceEdgeIds(id);
            if (legEdges.Length != 4 || legEdges.Any(edge => !IsAffineBooleanEdge(GetEdge(edge).Curve)) ||
                (face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.NurbsForm, relativeTolerance: 0)) is not { } plane)
                return false;
            // The rectangle proof uses the affine chart of the original spline without editing the source face.
            var affine = face.Plane is not null ? face : new BrepFace(plane, face.Surface.ActiveSurfaceBounds, face.Loops.ToArray());
            if (!TryReadOrthogonalStrip(affine, rail, near, far, p, q, axis, proof, out strip))
                return false;
            var freeCorner = strip.FreeCorner;
            var free = legEdges.SelectMany(edge =>
                new[] { GetEdge(edge).StartVertex!.Value, GetEdge(edge).EndVertex!.Value }).Distinct()
                .Where(vertex => GetVertex(vertex).Point == freeCorner).ToArray();
            if (free is not [var end])
                return false;
            return id == firstLeg
                ? TryReadEndProfile(legEdges, end, near, out profileLine)
                : TryReadEndProfile(legEdges, near, end, out profileLine);
        }

        Vector3d OrientedNormal(BrepFaceId id, Vector3d natural) =>
            Array.Find(sides, side => side.Face == id).IsReversed ? natural : natural.Scale(-1);
        bool Agrees(Vector3d first, Vector3d second) =>
            (new RoundedVector3d(first) - new RoundedVector3d(second)).ScaledLength().TightMultiply(scale).High <= proof;
    }

    private bool TryReadEndProfile(BrepEdgeId[] edges, BrepVertexId start, BrepVertexId end, out BSplineCurve profile)
    {
        profile = null!;
        var matches = edges.Where(id => OrthogonalSheetEdgeJoins(GetEdge(id), start, end)).ToArray();
        if (matches is not [var match])
            return false;
        var edge = GetEdge(match);
        if (BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } form)
            return false;
        profile = edge.StartVertex == start ? form : form.Reverse();
        return true;
    }

    private bool IsRuledBend(BrepFace face, Vector3d step, double proof)
    {
        var domain = face.Surface.ActiveSurfaceBounds;
        if (face.ModeledDomain is { } modeled && modeled != domain)
            return false;
        var surface = face.Surface;
        var alongU = surface.DegreeU == 1 && surface.ControlPointCountU == 2;
        if (!alongU && !(surface.DegreeV == 1 && surface.ControlPointCountV == 2))
            return false;
        var count = alongU ? surface.ControlPointCountV : surface.ControlPointCountU;
        var stride = alongU ? 1 : 2;
        var offset = alongU ? count : 1;
        var controls = surface.ControlPoints;
        var weights = surface.Weights;
        if (controls[offset].OffsetFrom(controls[0]).Dot(step) < 0)
            step = step.Scale(-1);
        for (var i = 0; i < count; i++)
        {
            var first = i * stride;
            var last = first + offset;
            if ((!weights.IsEmpty && (!(weights[first] > 0) || weights[first] != weights[last])) ||
                !OrthogonalSheetPointsAgree(controls[last], controls[first].Along(step, 1), proof))
                return false;
        }
        var loop = GetLoop(face.Loops[0]);
        if (loop.TrimCount != 4)
            return false;
        var sides = new HashSet<int>();
        for (var i = 0; i < loop.TrimCount; i++)
        {
            var trim = loop.GetTrim(i);
            var parameter = trim.ParameterCurve;
            if (trim.Edge is null || BrepCurveGeometry.ReadExactAffineSpline(parameter, new(parameter.DomainStart, parameter.DomainEnd))
                is not { Degree: 1, ControlPoints.Length: 2, Weights.IsEmpty: true })
                return false;
            var a = EvaluateParameterTrim(trim, 0);
            var b = EvaluateParameterTrim(trim, 1);
            if (a.X == b.X && Ends(a.Y, b.Y, domain.V))
                sides.Add(a.X == domain.U.Min ? 0 : a.X == domain.U.Max ? 1 : -1);
            else if (a.Y == b.Y && Ends(a.X, b.X, domain.U))
                sides.Add(a.Y == domain.V.Min ? 2 : a.Y == domain.V.Max ? 3 : -1);
            else
                return false;
        }
        return sides.Count == 4 && !sides.Contains(-1);

        static bool Ends(double a, double b, ParameterInterval range) =>
            a == range.Min && b == range.Max || b == range.Min && a == range.Max;
    }

    private sealed record BendSheetSkin(BrepFaceId[] Faces, BrepEdgeId[] Edges);

    private sealed record BendSheetLineage(int[][] Faces, int[][] Edges);

    private BendSheetSkin? MatchBendSheetSkin(Brep result, Func<BrepVertexId, Point3d> expectedVertex,
        Func<BrepEdgeId, BrepEdge?> expectedEdge, double proof, CancellationToken cancellationToken)
    {
        var map = new BrepVertexId[_vertices.Length];
        var matches = new HashSet<BrepVertexId>();
        for (var i = 0; i < _vertices.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var point = expectedVertex(new(i));
            var candidates = Enumerable.Range(0, result._vertices.Length).Where(index =>
                OrthogonalSheetPointsAgree(point, result._vertices[index].Point, proof)).ToArray();
            if (candidates is not [var match] || !matches.Add(new(match)))
                return null;
            map[i] = new(match);
        }
        var retained = new BrepEdgeId[_edges.Length];
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (expectedEdge(new(i)) is not { } source)
                return null;
            var start = map[source.StartVertex!.Value.Index];
            var end = map[source.EndVertex!.Value.Index];
            var candidates = Enumerable.Range(0, result._edges.Length)
                .Where(index => OrthogonalSheetEdgeJoins(result._edges[index], start, end)).ToArray();
            if (candidates is not [var match])
                return null;
            var edge = result._edges[match];
            if (!source.Curve.TryBoundCorrespondenceGap(source.Interval, edge.Curve, edge.Interval, out var gap,
                reverseSecond: edge.StartVertex != start, cancellationToken: cancellationToken) || gap > proof)
                return null;
            retained[i] = new(match);
        }
        var faces = new BrepFaceId[_faces.Length];
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var expected = GetLoop(_faces[i].Loops[0]).Edges.ToArray().Select(use => retained[use.Edge.Index]).ToHashSet();
            var candidates = Enumerable.Range(0, result._faces.Length).Where(index => expected.SetEquals(result.GetFaceEdgeIds(new(index))))
                .ToArray();
            if (candidates is not [var match])
                return null;
            faces[i] = new(match);
        }
        return new(faces, retained);
    }

    private BendSheetLineage? ReadBendSheetLineage(Brep result, BendSheetSkin first, BendSheetSkin last)
    {
        if ((result._faces.Length, result._edges.Length, result._vertices.Length) != (10, 24, 16) ||
            first.Faces.Concat(last.Faces).Distinct().Count() != 2 * _faces.Length ||
            first.Edges.Concat(last.Edges).Distinct().Count() != 2 * _edges.Length)
            return null;

        // As for a single-face sheet, the raw source order is first skin, second skin, then generated walls.
        // Every wall's source is determined from its matched rail edges, after any coplanar coalescing.
        var faces = Enumerable.Repeat(Array.Empty<int>(), result._faces.Length).ToArray();
        for (var i = 0; i < first.Faces.Length; i++)
        {
            faces[first.Faces[i].Index] = [i];
            faces[last.Faces[i].Index] = [i + _faces.Length];
        }
        var edges = Enumerable.Repeat(Array.Empty<int>(), result._edges.Length).ToArray();
        for (var i = 0; i < first.Edges.Length; i++)
        {
            edges[first.Edges[i].Index] = [i];
            edges[last.Edges[i].Index] = [i + _edges.Length];
        }
        return new(faces, edges);
    }

    private Brep PromoteBendSheetWalls(BendSheetLineage lineage, double proof, CancellationToken cancellationToken)
    {
        var walls = Enumerable.Range(0, _faces.Length).Where(i => lineage.Faces[i].Length == 0)
            .Select(i => new BrepFaceId(i)).ToArray();
        var (planar, promoted) = PromotePlanarFaces(walls, proof, out _, cancellationToken);
        if (promoted.Length != walls.Length)
            return this;
        foreach (var edge in walls.SelectMany(id => GetFaceEdgeIds(id)).Distinct())
            if (!planar.TryBoundEdgeTrimGap(edge, proof, out _, cancellationToken))
                return this;
        return planar.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid &&
            planar.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward ? planar : this;
    }

    private static BSplineCurve ScaleBendSection(BSplineCurve arc, Point3d center, double scale) =>
        new(arc.Degree, Array.ConvertAll(arc.ControlPoints.ToArray(), point => center.Along(point.OffsetFrom(center), scale)), arc.Knots, arc.Weights);

    private static BSplineCurve TranslateSection(BSplineCurve curve, Vector3d step) =>
        (BSplineCurve)MapCurve(curve, Transform3d.Identity.Translate(step));
}
