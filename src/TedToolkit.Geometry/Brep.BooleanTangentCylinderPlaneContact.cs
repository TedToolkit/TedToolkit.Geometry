// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the held generator case in surface/cone/p3.rs (WR-510) and issue #18639.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static Brep? TryUnionTangentCylinderPlane(Brep first, Brep second, double tolerance,
        CancellationToken cancellationToken, BrepBooleanTrace? provenance)
    {
        try
        {
            var tracking = provenance is null ? null : new BrepTangentUnionTracking(cylinderIsOther: first._faces.Length == 6);
            var trial = first._faces.Length == 3 && second._faces.Length == 6
                ? BuildTangentCylinderPlaneUnion(first, second, tolerance, cancellationToken, tracking)
                : second._faces.Length == 3 && first._faces.Length == 6
                    ? BuildTangentCylinderPlaneUnion(second, first, tolerance, cancellationToken, tracking)
                    : null;
            return ValidateTangentUnion(trial, provenance, tracking, cancellationToken);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private static Brep? BuildTangentCylinderPlaneUnion(Brep cylinder, Brep block, double tolerance,
        CancellationToken cancellationToken, BrepTangentUnionTracking? tracking)
    {
        if (cylinder._faces.Length != 3 || cylinder._edges.Length != 3 || cylinder._vertices.Length != 2 ||
            block._faces.Length != 6 || block._edges.Length != 12 || block._vertices.Length != 8 ||
            block._faces.Any(face => face.MassAttribute.HasValue || face.SurfaceLabel is not null ||
                face.ProceduralBlend is not null || face.ProceduralSweep is not null || face.DraftedSurface is not null) ||
            block._edges.Any(edge => edge.MassAttribute.HasValue) ||
            block._vertices.Any(vertex => vertex.MassAttribute.HasValue) ||
            ReadAxialBody(cylinder, null, tolerance, cancellationToken) is not { Walls: [var wall] } axial ||
            cylinder.GetFace(wall.Face).SurfaceLabel is not CylinderFaceLabel label ||
            cylinder.GetFace(wall.Face).Surface.RecognizeAnalyticSupport(0) is not CylinderSurface3d support ||
            !block.TryCollectSeparatedShellBoxes([], cancellationToken) || block.GetMaterialCensus() != (1, 0))
            return null;

        var seamId = wall.Band.Seam;
        var seam = cylinder.GetEdge(seamId);
        if (seam.Curve is not LineSegment3d generator || seam.Interval != new ParameterInterval(0, 1) ||
            seam.StartVertex is not { } start || seam.EndVertex is not { } end || start == end ||
            cylinder.GetVertex(start).Point != generator.Start || cylinder.GetVertex(end).Point != generator.End)
            return null;

        var axis = axial.Axis.ZAxis;
        var direction = generator.End.OffsetFrom(generator.Start);
        var axisDelta = generator.Start.OffsetFrom(axial.Axis.Origin);
        var radial = axisDelta.Subtract(axis.Scale(axisDelta.Dot(axis)));
        var scale = Math.Max(Math.Max(support.Radius, direction.Length),
            Math.Max(CoordinateScale(generator.Start), CoordinateScale(generator.End)));
        foreach (var vertex in block._vertices)
            scale = Math.Max(scale, CoordinateScale(vertex.Point));
        var contact = Math.Min(tolerance, DefaultTolerance);
        var angleAllowance = CertifiedGeometry.Gamma(64);
        var roundoff = Math.BitIncrement(angleAllowance * scale);
        if (!(roundoff <= contact / 128 && tolerance <= Math.Min(support.Radius, direction.Length) / 128) ||
            Math.Abs(label.Radius - support.Radius) > roundoff || !direction.TryNormalizeDirection(out var along) ||
            !radial.TryNormalizeDirection(out var outward) || along.Cross(axis).Length > angleAllowance ||
            !along.Cross(outward).TryNormalizeDirection(out var lateral) ||
            Math.Abs(along.Dot(outward)) > angleAllowance || Math.Abs(radial.Length - support.Radius) > roundoff)
            return null;

        var sides = ReadMaterialSides(block);
        var seenSides = 0;
        var margin = Math.BitIncrement(Math.Sqrt(2 * support.Radius * contact) + 2 * contact + roundoff);
        BrepFaceId? panel = null;
        PlanarSurface3d? panelPlane = null;
        var contactBand = contact;
        for (var i = 0; i < sides.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (sides[i] is not { } side || block.GetFace(side.Face).Plane is not { } plane ||
                !plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var normal))
                return null;
            if (!side.IsReversed)
                normal = normal.Scale(-1);
            var slot = ReadSide(normal);
            if (slot < 0 || (seenSides & (1 << slot)) != 0)
                return null;
            seenSides |= 1 << slot;
            var firstDistance = ReadOutwardDepth(generator.Start, plane, normal);
            var lastDistance = ReadOutwardDepth(generator.End, plane, normal);
            if (slot == 0)
            {
                // WR-510 reads an inward depth at the inclusive contact boundary as tangent.
                var contactScale = Math.Max(CoordinateScale(axial.Axis.Origin), CoordinateScale(plane.Origin)) + support.Radius;
                contactBand = contact + CertifiedGeometry.Gamma(32) * contactScale;
                if (!FitsContactBand(firstDistance, contactBand) || !FitsContactBand(lastDistance, contactBand))
                    return null;
                panel = side.Face;
                panelPlane = plane;
            }
            else if (slot == 2)
            {
                if (!(firstDistance.Magnitude <= roundoff && lastDistance.High < -margin))
                    return null;
            }
            else if (slot == 3)
            {
                if (!(lastDistance.Magnitude <= roundoff && firstDistance.High < -margin))
                    return null;
            }
            else if (!(Math.Max(firstDistance.High, lastDistance.High) < -margin))
                return null;
        }

        if (seenSides != 0b111111 || panel is not { } face || panelPlane is not { } front ||
            !TryProject(generator.Start, front, out var p) || !TryProject(generator.End, front, out var q) ||
            !BrepStitcher.TrySplitFaceByPlanarLines(block, face, [new LineSegment3d(p, q)],
                Math.Max(block.Tolerance, tolerance), cancellationToken, out var cut, tracking?.Panel) ||
            cut is not { Regions.Length: 2 } split)
            return null;

        var splitBlock = split.Body;
        var splitSeam = FindPanelSeam(splitBlock, split.Regions[0].Face, split.Regions[1].Face);
        if (splitSeam is not { } otherId || splitBlock.GetEdge(otherId) is not
            { Curve: LineSegment3d line, StartVertex: { } otherStart, EndVertex: { } otherEnd } other ||
            other.Interval != seam.Interval || otherStart == otherEnd ||
            splitBlock.GetVertex(otherStart).Point != line.Start || splitBlock.GetVertex(otherEnd).Point != line.End)
            return null;

        var reverse = Distance(line.Start, q) <= roundoff && Distance(line.End, p) <= roundoff;
        if (!reverse && !(Distance(line.Start, p) <= roundoff && Distance(line.End, q) <= roundoff))
            return null;
        var firstGap = Distance(generator.Start, reverse ? line.End : line.Start);
        var lastGap = Distance(generator.End, reverse ? line.Start : line.End);
        if (!(Math.Max(firstGap, lastGap) <= contactBand))
            return null;

        var joined = JoinTangentCylinderPlane(cylinder, seamId, splitBlock, otherId, reverse, firstGap, lastGap, tolerance, roundoff,
            cancellationToken, contactBand, tracking);
        return joined is not null && (joined._faces.Length, joined._edges.Length, joined._vertices.Length) == (10, 17, 10) ? joined : null;

        int ReadSide(Vector3d normal)
        {
            if (normal.Add(outward).Length <= angleAllowance)
                return 0;
            if (normal.Subtract(outward).Length <= angleAllowance)
                return 1;
            if (normal.Add(along).Length <= angleAllowance)
                return 2;
            if (normal.Subtract(along).Length <= angleAllowance)
                return 3;
            if (normal.Add(lateral).Length <= angleAllowance)
                return 4;
            return normal.Subtract(lateral).Length <= angleAllowance ? 5 : -1;
        }

        static RoundedInterval ReadOutwardDepth(Point3d point, PlanarSurface3d plane, Vector3d normal) =>
            (new RoundedVector3d(point) - new RoundedVector3d(plane.Origin)).Dot(new RoundedVector3d(normal));

        bool FitsContactBand(RoundedInterval outwardDepth, double band) => outwardDepth.High <= roundoff && outwardDepth.Low >= -band;

        static double CoordinateScale(Point3d p) => Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z)));

        static double Distance(Point3d a, Point3d b) => (new RoundedVector3d(a) - new RoundedVector3d(b)).ScaledLength().High;

        static bool TryProject(Point3d point, PlanarSurface3d plane, out Point3d foot)
        {
            foot = default;
            if (SurfaceProjector.ProjectPlaneDisplacement(plane, point.OffsetFrom(plane.Origin)) is not { } uv)
                return false;
            foot = plane.Evaluate(uv.X, uv.Y);
            return foot.IsFinite;
        }
    }

    private static BrepEdgeId? FindPanelSeam(Brep body, BrepFaceId first, BrepFaceId second)
    {
        BrepEdgeId? found = null;
        foreach (var loop in body.GetFace(first).Loops)
            foreach (var trim in body.GetLoop(loop).Edges)
            {
                var uses = body.GetRadialEdgeUses(trim.Edge);
                if (uses.Length != 2 || (uses[0].Face != second && uses[1].Face != second))
                    continue;
                if (found is not null)
                    return null;
                found = trim.Edge;
            }
        return found;
    }

    private static Brep? JoinTangentCylinderPlane(Brep cylinder, BrepEdgeId seam, Brep block, BrepEdgeId panelSeam,
        bool reverse, double firstGap, double lastGap, double tolerance, double roundoff, CancellationToken cancellationToken,
        double? certifiedContactBand, BrepTangentUnionTracking? tracking)
    {
        var all = BrepStitcher.Compose([cylinder, block], preserveRadialOrder: true);
        if (all._regions is not [{ IsExterior: true }, { IsVoid: false }, { IsVoid: false }] ||
            all._regions[0].Shells.Length != 2 || all._regions[1].Shells.Length != 1 || all._regions[2].Shells.Length != 1)
            return null;
        var contactBand = certifiedContactBand ?? Math.Min(tolerance, DefaultTolerance);
        var edgeIndex = cylinder._edges.Length + panelSeam.Index;
        var edges = all._edges.ToArray();
        var vertices = all._vertices.ToArray();
        var loops = all._loops.ToArray();
        var leader = edges[seam.Index];
        var follower = edges[edgeIndex];
        var keepStart = leader.StartVertex!.Value;
        var keepEnd = leader.EndVertex!.Value;
        var removeStart = (reverse ? follower.EndVertex : follower.StartVertex)!.Value;
        var removeEnd = (reverse ? follower.StartVertex : follower.EndVertex)!.Value;
        PreserveVertexZone(keepStart, removeStart);
        PreserveVertexZone(keepEnd, removeEnd);
        var seamZone = Math.Max(Math.Max(leader.Tolerance, follower.Tolerance), tolerance);

        for (var i = cylinder._edges.Length; i < edges.Length; i++)
        {
            var edge = edges[i];
            edges[i] = edge with { StartVertex = Map(edge.StartVertex), EndVertex = Map(edge.EndVertex) };
        }
        var blockUses = all.GetRadialEdgeUses(new(edgeIndex));
        if (blockUses.Length != 2 || blockUses[0].Face == blockUses[1].Face)
            return null;
        foreach (var use in blockUses)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var loopId = all.GetFace(use.Face).Loops[use.LoopIndex];
            var loop = loops[loopId.Index];
            var trims = new BrepTrim[loop.TrimCount];
            for (var i = 0; i < trims.Length; i++)
                trims[i] = loop.GetTrim(i);
            var trim = trims[use.TrimIndex];
            if (all.GetFace(use.Face).Plane is not { } plane || trim.ParameterCurve is not { } uv ||
                BrepCurveGeometry.ReadExactAffineSpline(uv, new(uv.DomainStart, uv.DomainEnd)) is not
                    { Degree: 1, ControlPoints.Length: 2, Weights.Length: 0 })
                return null;
            var aligned = RetimeBooleanTrim(trim, leader.Interval, reverse) with { Edge = seam };
            if (!FitsLift(plane, aligned, leader.Interval.Min) || !FitsLift(plane, aligned, leader.Interval.Max))
                return null;
            trims[use.TrimIndex] = aligned;
            loops[loopId.Index] = new(trims, loop.Vertex);
        }
        // Each retimed plane trim and the retained spatial seam are affine on the same interval.
        // Their endpoint bounds cover the whole seam and give just this edge the measured reach it needs.
        edges[seam.Index] = leader with { Tolerance = seamZone };

        var shell0 = all.GetShell(all._regions[0].Shells[0]);
        var shell1 = all.GetShell(all._regions[0].Shells[1]);
        BrepShell[] shells =
        [
            new(new(0), [.. shell0.Faces, .. shell1.Faces]),
            new(new(1), all.GetShell(all._regions[1].Shells[0]).Faces.ToArray()),
            new(new(2), all.GetShell(all._regions[2].Shells[0]).Faces.ToArray()),
        ];
        BrepRegion[] regions = [new(true, [new(0)]), new(false, [new(1)]), new(false, [new(2)])];
        var draft = new Brep(vertices, edges, loops, all._faces, shells, regions, tolerance: tolerance);
        var usesAtSeam = draft.WalkEdgeUses()[seam.Index];
        if (usesAtSeam is not { Count: 4 })
            return null;
        var owners = draft.ReadFaceSideShells();
        if (!ReadSector(1, out var firstMaterial, out var firstExterior) ||
            !ReadSector(2, out var secondMaterial, out var secondExterior))
            return null;
        var radial = (BrepEdgeUseReference[]?[])all._authoredRadialUses!.Clone();
        radial[seam.Index] = [firstMaterial, firstExterior, secondMaterial, secondExterior];
        var assembled = new Brep(vertices, edges, loops, all._faces, shells, regions, radial, tolerance: tolerance)
            .ReanchorAuthoredRadialUses(cancellationToken);
        var compact = BrepStitcher.KeepFaces(assembled, Enumerable.Repeat(true, all._faces.Length).ToArray(),
            out var compactEdges, out var compactVertices, keepRadialOrder: true);
        if (!compact.IsClosedTouchingSolids || compact.GetMaterialCensus() != (2, 0) ||
            compact.CheckTopology(cancellationToken).Length != 0 || !compactEdges.TryGetValue(seam, out var compactSeam) ||
            !compactVertices.TryGetValue(keepStart, out var compactStart) || !compactVertices.TryGetValue(keepEnd, out var compactEnd) ||
            compact.GetEdge(compactSeam) is not { StartVertex: { } seamStart, EndVertex: { } seamEnd } ||
            seamStart != compactStart || seamEnd != compactEnd || compact.GetRadialEdgeUses(compactSeam).Length != 4)
            return null;
        var covered = compact.CoverTangentEndpointZones(compactStart, compactEnd, firstGap, lastGap, contactBand, roundoff,
            cancellationToken);
        if (covered is not null)
            tracking?.RecordSelection(cylinder, covered, compactEdges, compactVertices);
        return covered;

        void PreserveVertexZone(BrepVertexId keep, BrepVertexId remove)
        {
            var vertex = vertices[keep.Index];
            vertices[keep.Index] = vertex with { Tolerance = Math.Max(vertex.Tolerance, vertices[remove.Index].Tolerance) };
        }

        BrepVertexId? Map(BrepVertexId? id) => id == removeStart ? keepStart : id == removeEnd ? keepEnd : id;

        bool FitsLift(PlanarSurface3d plane, BrepTrim trim, double t)
        {
            var parameter = trim.ParameterCurve.Evaluate(t);
            var lift = plane.Evaluate(parameter.X, parameter.Y);
            var gap = (new RoundedVector3d(lift) - new RoundedVector3d(leader.Curve.Evaluate(t))).ScaledLength().High;
            if (!(gap <= contactBand))
                return false;
            seamZone = Math.Max(seamZone, gap);
            return true;
        }

        bool ReadSector(int material, out BrepEdgeUseReference interior, out BrepEdgeUseReference exterior)
        {
            interior = exterior = default;
            var foundInterior = false;
            var foundExterior = false;
            foreach (var use in usesAtSeam)
            {
                var side = 2 * use.Face.Index + (use.IsUpper ? 1 : 0);
                if (owners[side] == material && owners[side ^ 1] == 0)
                {
                    if (foundInterior)
                        return false;
                    interior = use;
                    foundInterior = true;
                }
                else if (owners[side] == 0 && owners[side ^ 1] == material)
                {
                    if (foundExterior)
                        return false;
                    exterior = use;
                    foundExterior = true;
                }
            }
            return foundInterior && foundExterior;
        }
    }

    private Brep? CoverTangentEndpointZones(BrepVertexId first, BrepVertexId last, double firstPairGap,
        double lastPairGap, double contact, double roundoff, CancellationToken cancellationToken)
    {
        var vertices = (BrepVertex[])_vertices.Clone();
        if (!Cover(first, firstPairGap) || !Cover(last, lastPairGap))
            return null;
        return new Brep(vertices, _edges, _loops, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);

        bool Cover(BrepVertexId vertex, double pairGap)
        {
            var anchor = vertices[vertex.Index];
            var maximumGap = 0d;
            var incidents = 0;
            var allowance = Math.Min(contact, ((RoundedInterval)pairGap).TightAdd(roundoff).TightAdd(roundoff).High);
            var diameterLimit = 2 * allowance;
            if (!double.IsFinite(diameterLimit) || !(anchor.Tolerance <= diameterLimit))
                return false;
            for (var i = 0; i < _edges.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var edge = _edges[i];
                var atStart = edge.StartVertex == vertex;
                var atEnd = edge.EndVertex == vertex;
                if (!atStart && !atEnd)
                    continue;
                foreach (var use in GetRadialEdgeUses(new(i)))
                {
                    var face = GetFace(use.Face);
                    var trim = GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                    if (trim.Edge != new BrepEdgeId(i) || trim.ParameterCurve is null ||
                        atStart && !ReadEndpoint(use, face, trim, trim.IsReversed) ||
                        atEnd && !ReadEndpoint(use, face, trim, !trim.IsReversed))
                        return false;
                }
            }
            if (incidents == 0)
                return false;

            // Full checks incident endpoint and face gaps against half the stored vertex tolerance.
            var zone = anchor.Tolerance == 0 && maximumGap <= roundoff ? 0 :
                Math.Max(anchor.Tolerance, 2 * maximumGap);
            if (!(zone <= diameterLimit))
                return false;
            vertices[vertex.Index] = anchor with { Tolerance = zone };
            return true;

            bool ReadEndpoint(BrepEdgeUseReference use, BrepFace face, BrepTrim trim, bool atEnd)
            {
                if (GetEdgeUseVertexGap(use, atEnd) is not { FaceFoot: { } foot } gap || gap.Vertex != vertex)
                    return false;
                var uv = EvaluateParameterTrim(trim, atEnd ? 1 : 0);
                var lift = face.Plane?.Evaluate(uv.X, uv.Y) ?? face.Surface.Evaluate(uv.X, uv.Y);
                var measured = Math.Max(gap.EdgeDistance, foot.Distance);
                var upper = Math.Max(Math.Max(measured, DistanceTo(gap.EdgePoint)), Math.Max(DistanceTo(foot.Point), DistanceTo(lift)));
                if (!(upper <= allowance))
                    return false;
                maximumGap = Math.Max(maximumGap, upper);
                incidents++;
                return true;
            }

            double DistanceTo(Point3d witness) =>
                (new RoundedVector3d(witness) - new RoundedVector3d(anchor.Point)).ScaledLength().High;
        }
    }
}
