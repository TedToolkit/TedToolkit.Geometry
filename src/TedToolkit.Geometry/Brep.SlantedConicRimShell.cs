// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the convex slanted-rim shell regression in solidcore-ops/src/offset/tests.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryShellClosedSlantedConicRim(double thickness, double tolerance, CancellationToken cancellationToken,
        ShellLineage? lineage)
    {
        if (!(tolerance > 0 && tolerance <= SurfaceParameterCurves.MaximumTolerance) ||
            ReadSlantedConicStock(tolerance) is not { } stock)
            return null;

        cancellationToken.ThrowIfCancellationRequested();
        var round = stock.Definition.Radius;
        var radius = stock.Cylinder.Radius;
        var axis = stock.BottomNormal.Scale(-1);
        var cosine = stock.CapNormal.Dot(axis);
        var tilt = stock.CapNormal.Cross(axis).Length;
        var center = stock.Cylinder.Frame.Origin;
        var bottom = center.Along(axis, stock.BottomPlane.Origin.OffsetFrom(center).Dot(axis));
        var height = stock.CapPlane.Origin.OffsetFrom(bottom).Dot(stock.CapNormal) / cosine;
        var leaderRadius = radius - round;
        var leaderHeight = height - round / cosine;
        var margin = 8 * tolerance;
        if (!(cosine > 0 && tilt > 1e-8 && leaderRadius > margin &&
            leaderHeight - leaderRadius * (tilt / cosine) - round > margin && double.IsFinite(height)))
            return null;

        var bottomRail = GetEdge(stock.Edges.BottomRail);
        if (bottomRail.StartVertex is not { } seamVertex || bottomRail.EndVertex != seamVertex ||
            !Frame3d.TryCreateFromStep(bottom, axis, GetVertex(seamVertex).Point.OffsetFrom(bottom), out var frame))
            return null;

        var buildTolerance = stock.Definition.ClassificationTolerance;
        if (!(buildTolerance > 0 && buildTolerance <= SurfaceParameterCurves.MaximumTolerance))
            return null;
        var fit = Math.Min(tolerance, Tolerance) / 8;
        if (!(fit > 0))
            return null;
        var xSlope = -stock.CapNormal.Dot(frame.XAxis) / cosine;
        var ySlope = -stock.CapNormal.Dot(frame.YAxis) / cosine;
        var tilts = new Vector2d(SlopeDegrees(xSlope), SlopeDegrees(ySlope));
        var placement = Transform3d.FromFrame(frame);

        // Reconstruct the complete outer cell to verify the original charts, loops, seams and
        // contact branch. A valid round label or an interior sample would not prove coverage.
        var reference = BuildSlantedConicStock(radius, 0, height, tilts, round, buildTolerance, cancellationToken);
        if (reference is null)
            return null;
        reference = reference.Transform(placement, preserveTolerances: true);
        if (reference.ReadSlantedConicStock(tolerance) is not { } referenceStock ||
            !MatchesSlantedConicStock(reference, stock, referenceStock, fit, cancellationToken) ||
            !HasCertifiedSlantedConicTrims(fit, cancellationToken))
            return null;

        var leaderPlane = new PlanarSurface3d(stock.CapPlane.Origin.Along(stock.CapNormal, -round),
            stock.CapPlane.AxisU, stock.CapPlane.AxisV);
        var leaderCylinder = new CylinderSurface3d(frame, leaderRadius);
        if (!ProvesSlantedConicLeader(stock, leaderPlane, leaderCylinder, fit, cancellationToken))
            return null;
        if (ReadOutwardSlantedStock(fit, cancellationToken) is not { } original)
            throw new ArgumentException("Shelling requires a valid outward solid.");

        var movedRadius = radius + thickness;
        var movedRound = round + thickness;
        if (!(movedRound > tolerance && movedRadius > tolerance))
            throw new NotSupportedException("The inward wall must retain a regular slanted conic round.");

        // Adding the round radius to the center cell offsets the cap and cylinder together.
        // The independently moved bottom plane still intersects the cylinder at a sharp rim.
        // The round and bottom move by the same signed distance in the clearance bound above.
        var moved = BuildSlantedConicStock(movedRadius, -thickness, height + thickness / cosine,
            tilts, movedRound, Math.Min(buildTolerance, movedRound / 8), cancellationToken);
        if (moved is null)
            throw new InvalidOperationException("The offset slanted conic rim could not be joined.");
        moved = moved.Transform(placement, preserveTolerances: true);
        if (moved.ReadSlantedConicStock(tolerance) is not { } movedStock ||
            !moved.ProvesSlantedConicLeader(movedStock, leaderPlane, leaderCylinder, fit, cancellationToken) ||
            Math.Abs(movedStock.Cylinder.Radius - movedRadius) > fit ||
            movedStock.Cylinder.Frame.ZAxis.Cross(axis).Length > 1e-12 ||
            movedStock.Cylinder.Frame.Origin.OffsetFrom(bottom).Cross(axis).Length > fit ||
            Math.Abs(movedStock.Definition.Radius - movedRound) > fit ||
            !MatchesPlaneOffset(stock.BottomPlane, stock.BottomNormal, movedStock.BottomPlane, movedStock.BottomNormal,
                thickness, fit) ||
            !MatchesPlaneOffset(stock.CapPlane, stock.CapNormal, movedStock.CapPlane, movedStock.CapNormal, thickness, fit) ||
            !moved.HasCertifiedSlantedConicTrims(fit, cancellationToken) ||
            moved.ReadOutwardSlantedStock(fit, cancellationToken) is not { } offset)
            throw new InvalidOperationException("The rebuilt boundary does not certify the slanted conic offset.");

        // Both the convex parallel body and the bottom halfspace expand with positive thickness.
        // Compose the expanded boundary outside and retain the original solid as the closed void.
        var inward = thickness < 0;
        var (outer, outerStock, inner, innerStock) = inward ? (original, stock, offset, movedStock) :
            (offset, movedStock, original, stock);
        var outerUses = outerStock.Faces.Select(outer.ReadOutwardFaceUse).ToArray();
        var innerUses = innerStock.Faces.Select(inner.ReadOutwardFaceUse)
            .Select(use => new BrepFaceUse(new(outer._faces.Length + use.Face.Index), !use.IsReversed)).ToArray();
        var result = BuildNestedWall(BrepStitcher.Compose([outer, inner]), outerUses, [innerUses], tolerance, cancellationToken);
        if (lineage is not null)
        {
            var origins = ReadSlantedConicOffsetOrigins(offset, stock, movedStock, inward, frame, fit, cancellationToken);
            lineage.ReadClosedMappedOffset(this, origins);
        }
        return result;

        static double SlopeDegrees(double slope) => Math.Abs(slope) <= CertifiedGeometry.Gamma(64)
            ? 0 : Math.Atan(slope) * 180 / Math.PI;

        static bool MatchesPlaneOffset(PlanarSurface3d source, Vector3d sourceNormal, PlanarSurface3d moved,
            Vector3d movedNormal, double distance, double fit) => sourceNormal.Dot(movedNormal) > 0 &&
            sourceNormal.Cross(movedNormal).Length <= 1e-12 &&
            Math.Abs(moved.Origin.OffsetFrom(source.Origin).Dot(sourceNormal) - distance) <= fit;
    }

    private SupportOffsetLineage ReadSlantedConicOffsetOrigins(Brep offset, SlantedConicStock stock, SlantedConicStock moved,
        bool inward, Frame3d seamFrame, double fit, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        // Rim insertion anchors the section seam where the offset wall's ruling meets
        // the leader. Confirm both seams use that station and contract the larger section.
        var (outer, outerStock, inner, innerStock) = inward ? (this, stock, offset, moved) :
            (offset, moved, this, stock);
        if (outerStock.Definition.Leader is not BSplineCurve outerLeader || innerStock.Definition.Leader is not BSplineCurve innerLeader ||
            !OnSeamRuling(outer, outerStock) || !OnSeamRuling(inner, innerStock))
            throw MissingCorrespondence();
        var outerCenter = outerLeader.ControlPoints[0];
        var innerCenter = innerLeader.ControlPoints[0];
        if ((new RoundedVector3d(outerCenter) - new RoundedVector3d(innerCenter)).ScaledLength().High > fit)
            throw MissingCorrespondence();

        var ratio = innerStock.Definition.Radius / outerStock.Definition.Radius;
        var shift = outerCenter.OffsetFrom(default).Scale(1 - ratio).AsPoint();
        var contractedSection = new Transform3d(shift, new(ratio, 0, 0), new(0, ratio, 0), new(0, 0, ratio));
        var outerSeam = outer.GetEdge(outerStock.Edges.RoundSeam);
        var innerSeam = inner.GetEdge(innerStock.Edges.RoundSeam);
        if (!(ratio > 0 && ratio < 1) || !FitsSlantedConicCurve(innerSeam.Curve, outerSeam.Curve, fit,
                innerSeam.Interval, outerSeam.Interval, contractedSection))
            throw MissingCorrespondence();

        // Roles come from their incident supports and closing vertices. Use the offset
        // cell's actual IDs so the map follows its storage order in the composed result.
        var faceOrigins = new int[offset._faces.Length][];
        for (var i = 0; i < stock.Faces.Length; i++)
            faceOrigins[moved.Faces[i].Index] = [stock.Faces[i].Index];
        var edgeOrigins = new int[offset._edges.Length][];
        var sourceEdges = stock.Edges.InRoleOrder();
        var movedEdges = moved.Edges.InRoleOrder();
        for (var i = 0; i < sourceEdges.Length; i++)
            edgeOrigins[movedEdges[i].Index] = [sourceEdges[i].Index];
        return new(faceOrigins, edgeOrigins);

        bool OnSeamRuling(Brep cell, SlantedConicStock roles)
        {
            var edge = cell.GetEdge(roles.Edges.WallSeam);
            if (BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } curve)
                return false;
            var center = new RoundedVector3d(seamFrame.Origin);
            var x = new RoundedVector3d(seamFrame.XAxis);
            var y = new RoundedVector3d(seamFrame.YAxis);
            foreach (var point in curve.ControlPoints)
            {
                var delta = new RoundedVector3d(point) - center;
                if (!(delta.Dot(y).Magnitude <= fit && delta.Dot(x).TightSubtract(roles.Cylinder.Radius).Magnitude <= fit))
                    return false;
            }
            return true;
        }

        static NotSupportedException MissingCorrespondence() =>
            new("The slanted conic shell cannot certify its source seam correspondence.");
    }

    private Brep? ReadOutwardSlantedStock(double fit, CancellationToken cancellationToken)
    {
        var check = CheckOutwardSolid(cancellationToken: cancellationToken);
        if (check.IsOutward || check.Status == BrepSolidCheckStatus.VolumeUnavailable && HasOutwardWallShells(cancellationToken))
            return this;
        if (check.Status != BrepSolidCheckStatus.InvalidToleranceGap || check.Gaps is not { UnmeasuredGapCount: 0 } report)
            return null;

        // In this certified stock the vertex and its incident curves and surfaces are
        // evaluated separately after placement. Reconcile only endpoint roundoff left
        // by that arithmetic, using the same coordinate scale as the trim-foot check.
        BrepVertex[]? vertices = null;
        foreach (var issue in report.Issues)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var kind = issue.Kind;
            if (issue.Vertex is not { } vertex || kind is not (BrepToleranceGapKind.StartVertexEdge or
                BrepToleranceGapKind.EndVertexEdge or BrepToleranceGapKind.StartVertexFace or BrepToleranceGapKind.EndVertexFace))
                return null;
            var atEnd = kind is BrepToleranceGapKind.EndVertexEdge or BrepToleranceGapKind.EndVertexFace;
            if (GetEdgeUseVertexGap(issue.Occurrence, atEnd) is not { FaceFoot: { } foot } gap || gap.Vertex != vertex)
                return null;
            var witness = kind is BrepToleranceGapKind.StartVertexFace or BrepToleranceGapKind.EndVertexFace ? foot.Point : gap.EdgePoint;
            var scale = Math.Max(gap.VertexPoint.MaximumMagnitude, witness.MaximumMagnitude);
            var roundoff = ((RoundedInterval)scale).TightMultiply(Math.BitIncrement(CertifiedGeometry.Gamma(512))).High;
            var limit = Math.Min(roundoff, fit / 32);
            var distance = (new RoundedVector3d(gap.VertexPoint) - new RoundedVector3d(witness)).ScaledLength().High;
            if (!(issue.Distance <= limit && distance <= limit))
                return null;

            vertices ??= (BrepVertex[])_vertices.Clone();
            var old = vertices[vertex.Index];
            // The stored zone is a diameter. Its outward enclosure covers the endpoint
            // while keeping any added zone far below the certified whole-trim fit.
            var diameter = Math.BitIncrement(((RoundedInterval)distance).TightMultiply(2).High);
            vertices[vertex.Index] = old with { Tolerance = Math.Max(old.Tolerance, diameter) };
        }
        if (vertices is null)
            return null;
        var verified = new Brep(vertices, _edges, _loops, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
        return verified.HasValidShellOrientation(allowCurvedProof: true, cancellationToken) ? verified : null;
    }

    private SlantedConicStock? ReadSlantedConicStock(double tolerance)
    {
        if (_faces.Length != 4 || _edges.Length != 5 || _vertices.Length != 3 || _loops.Length != 4 ||
            _shells.Length != 2 || _regions.Length != 2 || !IsManifoldSolid || GetMaterialCensus() != (1, 0) ||
            _faces.Any(face => face.Loops.Length != 1 || face.MassAttribute.HasValue || face.ProceduralBlend is not null ||
                face.ProceduralSweep is not null || face.DraftedSurface is not null ||
                face.Surface.ActiveSurfaceBounds != face.NurbsForm.ActiveSurfaceBounds ||
                face.NurbsForm.ControlPoints.Length > 4096) ||
            _edges.Any(edge => edge.MassAttribute.HasValue || !edge.StartVertex.HasValue || !edge.EndVertex.HasValue) ||
            _vertices.Any(vertex => vertex.MassAttribute.HasValue))
            return null;

        var caps = new List<BrepFaceId>(2);
        BrepFaceId? round = null, wall = null;
        for (var i = 0; i < _faces.Length; i++)
        {
            var id = new BrepFaceId(i);
            var face = _faces[i];
            var loop = GetLoop(face.Loops[0]);
            if (loop.TrimCount != loop.Edges.Length || loop.Vertex.HasValue)
                return null;
            if (face.SurfaceLabel is ExactRoundFaceLabel && loop.TrimCount == 4 && !round.HasValue)
                round = id;
            else if (face.SurfaceLabel is null && loop.TrimCount == 1)
                caps.Add(id);
            else if ((face.SurfaceLabel is null or CylinderFaceLabel) && loop.TrimCount == 4 && !wall.HasValue)
                wall = id;
            else
                return null;
        }
        if (round is not { } roundId || wall is not { } wallId || caps.Count != 2 ||
            GetFace(roundId).SurfaceLabel is not ExactRoundFaceLabel
            {
                Class: ExactRoundClass.Conic, NetKind: ExactRoundNetKind.BSpline, RadiiCanChange: false,
                Radius: > 0 and < double.PositiveInfinity, Chamfer: null, Sagitta: 0,
                BallOnCollapsedSupport: false, Leader: BSplineCurve { Degree: 2 },
            } definition || definition.LeaderMap != new ExactRoundLeaderMap(0, 1, SurfaceParameterAxis.U) ||
            !GetFace(wallId).NurbsForm.TryRecognizeAnalyticSupport(0, out var actual) || !actual.IsCertified ||
            actual.Support is not CylinderSurface3d cylinder)
            return null;

        var (bottom, cap) = (caps[0], caps[1]);
        var (bottomRail, capRail) = (ReadDiskRail(bottom), ReadDiskRail(cap));
        if (HasRadialPair(bottomRail, bottom, roundId))
        {
            (bottom, cap) = (cap, bottom);
            (bottomRail, capRail) = (capRail, bottomRail);
        }
        if (!HasRadialPair(bottomRail, bottom, wallId) || !HasRadialPair(capRail, cap, roundId) ||
            ReadSlantedSupportPlane(bottom, tolerance) is not { } sole || ReadSlantedSupportPlane(cap, tolerance) is not { } lid)
            return null;

        var wallEdges = GetFaceEdgeIds(wallId);
        var roundEdges = GetFaceEdgeIds(roundId);
        if (wallEdges.Length != 3 || roundEdges.Length != 3 || !wallEdges.Contains(bottomRail) || !roundEdges.Contains(capRail))
            return null;
        var common = wallEdges.Intersect(roundEdges).ToArray();
        if (common.Length != 1 || !HasRadialPair(common[0], wallId, roundId))
            return null;
        var wallSeam = wallEdges.Single(edge => edge != bottomRail && edge != common[0]);
        var roundSeam = roundEdges.Single(edge => edge != capRail && edge != common[0]);
        if (!HasRadialPair(wallSeam, wallId, wallId) || !HasRadialPair(roundSeam, roundId, roundId) ||
            !ReadSlantedClosedRail(bottomRail, out var bottomVertex) || !ReadSlantedClosedRail(capRail, out var capVertex) ||
            !ReadSlantedClosedRail(common[0], out var wallVertex) || bottomVertex == capVertex || bottomVertex == wallVertex ||
            capVertex == wallVertex || !Connects(wallSeam, bottomVertex, wallVertex) || !Connects(roundSeam, wallVertex, capVertex) ||
            sole.Normal.Cross(cylinder.Frame.ZAxis).Length > 1e-12)
            return null;
        return new([wallId, bottom, cap, roundId], new(bottomRail, common[0], capRail, wallSeam, roundSeam),
            cylinder, sole.Plane, sole.Normal, lid.Plane, lid.Normal, definition);

        BrepEdgeId ReadDiskRail(BrepFaceId id) => GetLoop(GetFace(id).Loops[0]).Edges[0].Edge;

        bool HasRadialPair(BrepEdgeId edge, BrepFaceId a, BrepFaceId b)
        {
            var uses = GetRadialEdgeUses(edge);
            return uses.Length == 2 && ((uses[0].Face == a && uses[1].Face == b) || (uses[0].Face == b && uses[1].Face == a));
        }

        bool Connects(BrepEdgeId id, BrepVertexId a, BrepVertexId b)
        {
            var edge = GetEdge(id);
            return (edge.StartVertex == a && edge.EndVertex == b) || (edge.StartVertex == b && edge.EndVertex == a);
        }
    }

    private (PlanarSurface3d Plane, Vector3d Normal)? ReadSlantedSupportPlane(BrepFaceId id, double tolerance)
    {
        var face = GetFace(id);
        if (ReadAxialCapPlane(face, tolerance, allowCapRoundoff: true) is not { } plane ||
            !plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var normal))
            return null;
        // ReadAxialCapPlane can use a separately fitted plane. Align to the stored face chart.
        var bounds = face.NurbsForm.ActiveSurfaceBounds;
        var (_, du, dv) = face.NurbsForm.EvaluateWithDerivatives(bounds.U.Midpoint, bounds.V.Midpoint);
        if (du.Cross(dv).Dot(normal) < 0)
            normal = normal.Scale(-1);
        return (plane, ReadOutwardFaceUse(id).IsReversed ? normal.Scale(-1) : normal);
    }

    private bool ReadSlantedClosedRail(BrepEdgeId id, out BrepVertexId vertex)
    {
        var edge = GetEdge(id);
        vertex = edge.StartVertex.GetValueOrDefault();
        return edge.StartVertex.HasValue && edge.EndVertex == edge.StartVertex;
    }

    private static Brep? BuildSlantedConicStock(double radius, double bottom, double top, Vector2d tilts,
        double round, double tolerance, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var sharp = BrepPrimitives.CreateConeWithEllipticEnds(Frame3d.Identity.Translate(new(0, 0, bottom)),
            radius, radius, top - bottom, default, tilts);
        // The tilted disk has one boundary edge with points off the level of the bottom disk.
        var rims = new List<BrepEdgeId>(1);
        for (var i = 0; i < sharp._faces.Length; i++)
        {
            var loop = sharp.GetLoop(sharp._faces[i].Loops[0]);
            if (loop.TrimCount == 1 && loop.Edges.Length == 1 &&
                sharp.GetEdge(loop.Edges[0].Edge).StartVertex is { } start && sharp.GetVertex(start).Point.Z > bottom + tolerance)
                rims.Add(loop.Edges[0].Edge);
        }
        return rims.Count == 1 && ExactRoundBuilder.TryInsertExactConicRim(sharp, rims.ToArray(), round, out var rounded, tolerance)
            ? rounded : null;
    }

    private bool MatchesSlantedConicStock(Brep reference, SlantedConicStock stock, SlantedConicStock expected,
        double fit, CancellationToken cancellationToken)
    {
        var edgeMap = new Dictionary<BrepEdgeId, BrepEdgeId>();
        for (var i = 0; i < stock.Faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var a = GetFace(stock.Faces[i]);
            var b = reference.GetFace(expected.Faces[i]);
            if (!FitsSlantedConicNet(a.NurbsForm, b.NurbsForm, fit, roundChart: i == 3) ||
                !TryReadSlantedChartMap(b.NurbsForm.ActiveSurfaceBounds, a.NurbsForm.ActiveSurfaceBounds, out var chartMap) ||
                ReadOutwardFaceUse(stock.Faces[i]).IsReversed != reference.ReadOutwardFaceUse(expected.Faces[i]).IsReversed)
                return false;
            var loop = GetLoop(a.Loops[0]);
            var other = reference.GetLoop(b.Loops[0]);
            if (loop.TrimCount != other.TrimCount)
                return false;
            for (var j = 0; j < loop.TrimCount; j++)
            {
                var first = loop.Edges[j];
                var second = other.Edges[j];
                if (first.IsReversed != second.IsReversed ||
                    !FitsSlantedConicCurve(first.ParameterCurve, second.ParameterCurve, fit, chartMap: chartMap))
                    return false;
                if (edgeMap.TryGetValue(first.Edge, out var existing))
                {
                    if (existing != second.Edge)
                        return false;
                    continue;
                }
                if (edgeMap.ContainsValue(second.Edge))
                    return false;
                edgeMap.Add(first.Edge, second.Edge);
                var edge = GetEdge(first.Edge);
                var matched = reference.GetEdge(second.Edge);
                if (!FitsSlantedConicCurve(edge.Curve, matched.Curve, fit, edge.Interval, matched.Interval) ||
                    !FitsVertex(edge.StartVertex!.Value, matched.StartVertex!.Value) ||
                    !FitsVertex(edge.EndVertex!.Value, matched.EndVertex!.Value))
                    return false;
            }
        }
        return edgeMap.Count == _edges.Length;

        bool FitsVertex(BrepVertexId a, BrepVertexId b) =>
            (new RoundedVector3d(GetVertex(a).Point) - new RoundedVector3d(reference.GetVertex(b).Point)).ScaledLength().High <= fit;
    }

    private static bool FitsSlantedConicCurve(ICurve3d a, ICurve3d b, double fit,
        ParameterInterval? spanA = null, ParameterInterval? spanB = null, Transform3d? chartMap = null)
    {
        var aRange = spanA ?? new ParameterInterval(a.DomainStart, a.DomainEnd);
        var bRange = spanB ?? new ParameterInterval(b.DomainStart, b.DomainEnd);
        if (BrepCurveGeometry.ReadExactAffineSpline(a, aRange) is not { ControlPoints.Length: <= 4096 } first ||
            BrepCurveGeometry.ReadExactAffineSpline(b, bRange) is not { ControlPoints.Length: <= 4096 } second)
            return false;
        if (chartMap is not { } map || map == Transform3d.Identity)
            return first.FitsAlignedCurve(second, fit);
        return second.TryTransformAffineCertified(map, out var mapped, out var mapError) &&
            mapError <= fit && first.FitsAlignedCurve(mapped, fit - mapError);
    }

    private static bool TryReadSlantedChartMap(Bounds2d source, Bounds2d target, out Transform3d map)
    {
        if (source == target)
        {
            map = Transform3d.Identity;
            return true;
        }
        // Apply the same affine coordinate change used to compare the two support nets.
        var scaleU = target.Width / source.Width;
        var scaleV = target.Height / source.Height;
        var origin = new Point3d(Math.FusedMultiplyAdd(-scaleU, source.Min.X, target.Min.X),
            Math.FusedMultiplyAdd(-scaleV, source.Min.Y, target.Min.Y), 0);
        map = new(origin, new(scaleU, 0, 0), new(0, scaleV, 0), new(0, 0, 1));
        return scaleU > 0 && scaleV > 0 && double.IsFinite(scaleU) && double.IsFinite(scaleV) && origin.IsFinite;
    }

    private bool HasCertifiedSlantedConicTrims(double fit, CancellationToken cancellationToken)
    {
        // Each occurrence has its own UV chart, including the two uses of a seam.
        var standard = new ParameterInterval(0, 1);
        foreach (var face in _faces)
        foreach (var use in GetLoop(face.Loops[0]).Edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = GetEdge(use.Edge);
            var trim = use.ParameterCurve;
            var trimSpan = new ParameterInterval(trim.DomainStart, trim.DomainEnd);
            if (BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { ControlPoints.Length: <= 4096 } spatial ||
                BrepCurveGeometry.ReadExactAffineSpline(trim, trimSpan) is not { ControlPoints.Length: <= 4096 } uv ||
                !spatial.Reparameterize(standard).TryBoundLiftGap(uv.Reparameterize(standard), face.Surface, out var gap,
                    standard, resolution: fit / 16, sufficientBound: fit, cancellationToken) || gap > fit)
                return false;
        }
        return true;
    }

    private static bool FitsSlantedConicNet(BSplineSurface a, BSplineSurface b, double fit, bool roundChart = false)
    {
        if (a.DegreeU != b.DegreeU || a.DegreeV != b.DegreeV || a.ControlPointCountU != b.ControlPointCountU ||
            a.ControlPointCountV != b.ControlPointCountV || a.Weights.Length != b.Weights.Length)
            return false;
        var reference = b;
        if (a.ActiveSurfaceBounds != b.ActiveSurfaceBounds)
            b = b.Reparameterize(a.ActiveSurfaceBounds);
        if (!a.KnotsV.SequenceEqual(b.KnotsV))
            return false;
        var chartError = 0d;
        if (roundChart)
        {
            if (!a.KnotsU.SequenceEqual(reference.KnotsU) && !TryBoundRoundChartDrift(a, reference, out chartError))
                return false;
        }
        else if (!a.KnotsU.SequenceEqual(b.KnotsU))
            return false;

        var displacement = 0d;
        var weightGap = 0d;
        var reach = 0d;
        var origin = new RoundedVector3d(b.ControlPoints[0]);
        for (var i = 0; i < a.ControlPoints.Length; i++)
        {
            var point = new RoundedVector3d(b.ControlPoints[i]);
            displacement = Math.Max(displacement, (new RoundedVector3d(a.ControlPoints[i]) - point).ScaledLength().High);
            if (!a.Weights.IsEmpty)
            {
                var ratio = ((RoundedInterval)a.Weights[i]).TightDivide(b.Weights[i]);
                weightGap = Math.Max(weightGap, ratio.TightSubtract(1).Magnitude);
                reach = Math.Max(reach, (point - origin).ScaledLength().High);
            }
        }
        // The two nets share a nonnegative basis. Normalized rational coefficients add at
        // most the following weight-change term to the entire Cartesian control enclosure.
        return weightGap < 1 && ((RoundedInterval)reach).TightMultiply(weightGap).TightMultiply(2)
            .TightDivide(((RoundedInterval)1).TightSubtract(weightGap)).TightAdd(displacement).TightAdd(chartError).High <= fit;
    }

    private static bool TryBoundRoundChartDrift(BSplineSurface actual, BSplineSurface reference, out double error)
    {
        error = 0;
        if (ReadBezierBreaks(actual.KnotsU, actual.DegreeU) is not { } a ||
            ReadBezierBreaks(reference.KnotsU, reference.DegreeU) is not { } b || a.Length != b.Length ||
            ReadBezierBreaks(actual.KnotsV, actual.DegreeV) is not { Length: 2 } ||
            ReadBezierBreaks(reference.KnotsV, reference.DegreeV) is not { Length: 2 })
            return false;

        // Pairing the U spans by their endpoints preserves the normalized Bernstein basis.
        // Compare that piecewise affine map with the global affine chart map used by the trims.
        // Both are affine on every actual span, so their largest difference is at a breakpoint.
        var aWidth = ((RoundedInterval)a[^1]).TightSubtract(a[0]);
        var bWidth = ((RoundedInterval)b[^1]).TightSubtract(b[0]);
        var scale = bWidth.TightDivide(aWidth);
        var drift = 0d;
        var shortestSpan = double.PositiveInfinity;
        for (var i = 1; i < a.Length; i++)
        {
            var width = ((RoundedInterval)b[i]).TightSubtract(b[i - 1]);
            shortestSpan = Math.Min(shortestSpan, width.Low);
            if (i == a.Length - 1)
                continue;
            var mapped = ((RoundedInterval)a[i]).TightSubtract(a[0]).TightMultiply(scale).TightAdd(b[0]);
            drift = Math.Max(drift, mapped.TightSubtract(b[i]).Magnitude);
        }
        if (!(shortestSpan > 0 && double.IsFinite(shortestSpan) && double.IsFinite(drift)))
            return false;

        var reach = 0d;
        var origin = new RoundedVector3d(reference.ControlPoints[0]);
        foreach (var point in reference.ControlPoints)
            reach = Math.Max(reach, (new RoundedVector3d(point) - origin).ScaledLength().High);
        var minimumWeight = reference.Weights.IsEmpty ? 1 : double.PositiveInfinity;
        var maximumWeight = reference.Weights.IsEmpty ? 1 : 0d;
        foreach (var weight in reference.Weights)
        {
            minimumWeight = Math.Min(minimumWeight, weight);
            maximumWeight = Math.Max(maximumWeight, weight);
        }
        // For a centered rational net N/W, ||S|| <= reach. On a Bézier span of width h,
        // derivative controls give ||N'|| <= 2*d*wMax*reach/h and |W'| <= 2*d*wMax/h.
        // This bounds ||(N' - S*W')/W|| throughout each span, including its one-sided limits.
        var errorBound = ((RoundedInterval)drift).TightMultiply(4d * reference.DegreeU).TightMultiply(reach)
            .TightMultiply(maximumWeight).TightDivide(minimumWeight).TightDivide(shortestSpan);
        error = errorBound.High;
        return errorBound.IsFinite;

        static double[]? ReadBezierBreaks(ReadOnlySpan<double> knots, int degree)
        {
            var groups = knots.ToArray().GroupBy(knot => knot).ToArray();
            return groups.Length >= 2 && groups[0].Count() == degree + 1 && groups[^1].Count() == degree + 1 &&
                groups.Skip(1).SkipLast(1).All(group => group.Count() == degree)
                ? groups.Select(group => group.Key).ToArray() : null;
        }
    }

    private bool ProvesSlantedConicLeader(SlantedConicStock stock, PlanarSurface3d leaderPlane,
        CylinderSurface3d leaderCylinder, double fit, CancellationToken cancellationToken)
    {
        var definition = stock.Definition;
        var form = GetFace(stock.Faces[3]).NurbsForm;
        if (definition.Leader is not BSplineCurve { ControlPoints.Length: 9 } leader ||
            !ExactRoundBuilder.CertifyExactRoundForm(definition, form) ||
            !BothContactsMatch(definition.First, definition.Second) && !BothContactsMatch(definition.Second, definition.First))
            return false;

        var band = BSplineSurface.CreateRuledBand(leader, leader);
        if (!band.IsWithinStripSupport(band.ActiveSurfaceBounds, leaderPlane, 0, fit, cancellationToken) ||
            !band.IsWithinStripSupport(band.ActiveSurfaceBounds, leaderCylinder, 0, fit, cancellationToken))
            return false;

        // The four positive-weight quadratic spans must make a single directed turn about
        // the common axis. Positive cross products of all ordered control pairs bound the
        // sign of the angular derivative on each span, including its interior.
        var groups = leader.Knots.ToArray().GroupBy(knot => knot).ToArray();
        if (!groups.Select(group => group.Count()).SequenceEqual([3, 2, 2, 2, 3]) ||
            (new RoundedVector3d(leader.ControlPoints[0]) - new RoundedVector3d(leader.ControlPoints[^1])).ScaledLength().High > fit)
            return false;
        var knots = groups.Select(group => group.Key).ToArray();
        var winding = 0d;
        var sign = 0;
        var frame = leaderCylinder.Frame;
        var center = new RoundedVector3d(frame.Origin);
        var axisX = new RoundedVector3d(frame.XAxis);
        var axisY = new RoundedVector3d(frame.YAxis);
        for (var i = 1; i < knots.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var span = leader.Extract(new(knots[i - 1], knots[i]));
            if (span.ControlPoints.Length != 3)
                return false;
            var p = Components(span.ControlPoints[0]);
            var q = Components(span.ControlPoints[1]);
            var r = Components(span.ControlPoints[2]);
            var cross = Cross(p, r);
            var dot = p.X.TightMultiply(r.X).TightAdd(p.Y.TightMultiply(r.Y));
            if (!cross.IsFinite || !dot.IsFinite)
                return false;
            var turn = Math.Atan2(double.Lerp(cross.Low, cross.High, .5), double.Lerp(dot.Low, dot.High, .5));
            if (!double.IsFinite(turn))
                return false;
            if (i == 1)
                sign = Math.Sign(turn);
            if (!(sign * turn > 0 && Math.Abs(turn) < Math.PI && IsPositive(p, q) && IsPositive(p, r) && IsPositive(q, r)))
                return false;
            winding += turn;
        }
        return Math.Abs(Math.Abs(winding) - Math.Tau) <= 1e-10;

        bool BothContactsMatch(ExactRoundContact cylinder, ExactRoundContact cap) =>
            MatchesContact(cylinder, BlendSupportKind.Cylinder, stock.Faces[0]) &&
            MatchesContact(cap, BlendSupportKind.Plane, stock.Faces[2]);

        bool MatchesContact(ExactRoundContact contact, BlendSupportKind kind, BrepFaceId face) =>
            contact.Kind == kind && ExactRoundBuilder.ReadRoundSupportSpline(contact.Form) is { } support &&
            FitsSlantedConicNet(support, GetFace(face).NurbsForm, fit) &&
            Math.Abs(contact.CenterOffset - (ReadOutwardFaceUse(face).IsReversed ? definition.Radius : -definition.Radius)) <= fit;

        (RoundedInterval X, RoundedInterval Y) Components(Point3d point)
        {
            var radial = new RoundedVector3d(point) - center;
            return (radial.Dot(axisX), radial.Dot(axisY));
        }

        bool IsPositive((RoundedInterval X, RoundedInterval Y) a, (RoundedInterval X, RoundedInterval Y) b) =>
            Cross(a, b).TightMultiply(sign).Low > 0;

        static RoundedInterval Cross((RoundedInterval X, RoundedInterval Y) a, (RoundedInterval X, RoundedInterval Y) b) =>
            a.X.TightMultiply(b.Y).TightSubtract(a.Y.TightMultiply(b.X));
    }

    private sealed record SlantedConicStock(BrepFaceId[] Faces, SlantedConicEdges Edges, CylinderSurface3d Cylinder,
        PlanarSurface3d BottomPlane, Vector3d BottomNormal, PlanarSurface3d CapPlane, Vector3d CapNormal, ExactRoundFaceLabel Definition);

    private readonly record struct SlantedConicEdges(BrepEdgeId BottomRail, BrepEdgeId WallContact, BrepEdgeId CapContact,
        BrepEdgeId WallSeam, BrepEdgeId RoundSeam)
    {
        internal BrepEdgeId[] InRoleOrder() => [BottomRail, WallContact, CapContact, WallSeam, RoundSeam];
    }
}
