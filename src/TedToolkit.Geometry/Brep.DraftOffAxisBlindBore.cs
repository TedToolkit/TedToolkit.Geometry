// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the conic draft and continued bore boundary in SolidCore's offset/offset_executive/p2.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryDraftOffAxisBlindBore(IReadOnlyDictionary<BrepFaceId, DraftedFaceSurface> drafts, double tolerance,
        CancellationToken cancellationToken)
    {
        if (drafts.Count != 1 || (_faces.Length, _edges.Length, _vertices.Length, _shells.Length) != (5, 6, 4, 2))
            return null;
        var (outside, draft) = drafts.Single();
        if (draft.Support is not ConeSurface3d cone || GetFace(outside).SurfaceLabel is not CylinderFaceLabel outer ||
            _faces.Any(face => face.Tolerance != 0 || face.OffsetDefinition is not null || face.MassAttribute is not null ||
                face.DraftedSurface is not null || face.ProceduralBlend is not null ||
                face.ProceduralSweep is not null || face.ScrewSweepDefinition is not null || face.NativeScrewProvenance is not null) ||
            _edges.Any(edge => edge.MassAttribute is not null) || _vertices.Any(vertex => vertex.MassAttribute is not null))
            return null;
        cancellationToken.ThrowIfCancellationRequested();
        try
        {
            if (!CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return null;
            var roofs = Enumerable.Range(0, _faces.Length).Select(i => new BrepFaceId(i))
                .Where(id => GetFace(id) is { Plane: not null, Loops.Length: 2 }).ToArray();
            if (roofs is not [var roof] || !TryReadOnlyRim(GetFace(roof).Loops[0], out var outsideRoof) ||
                !TryReadOnlyRim(GetFace(roof).Loops[1], out var boreRoof) ||
                OtherFace(roof, outsideRoof) != outside || OtherFace(roof, boreRoof) is not { } inside ||
                GetFace(inside).SurfaceLabel is not CylinderFaceLabel bore || inside == outside ||
                ReadPeriodicBand(GetFace(outside), outsideRoof) is not { } fullOuter ||
                ReadPeriodicBand(GetFace(inside), boreRoof) is not { } fullBore ||
                OtherFace(outside, fullOuter.FarRim.Edge) is not { } baseFace ||
                OtherFace(inside, fullBore.FarRim.Edge) is not { } floorFace || baseFace == floorFace ||
                new HashSet<BrepFaceId> { outside, inside, roof, baseFace, floorFace }.Count != 5 ||
                !TryReadDraftDisk(baseFace, fullOuter.FarRim.Edge, out var basePlane) ||
                !TryReadDraftDisk(floorFace, fullBore.FarRim.Edge, out var floorPlane))
                return null;
            var roofPlane = GetFace(roof).Plane!;
            var axis = outer.Frame.ZAxis;
            if (roofPlane.Origin.OffsetFrom(basePlane.Origin).Dot(axis) < 0)
                axis = axis.Scale(-1);
            var origin = outer.Frame.Origin;
            var start = basePlane.Origin.GetSignedProjection(origin, axis);
            var end = roofPlane.Origin.GetSignedProjection(origin, axis);
            var floor = floorPlane.Origin.GetSignedProjection(origin, axis);
            var depth = end - floor;
            var scale = Math.Max(1, Math.Max(end - start, outer.Radius));
            var modelRoundoff = CertifiedGeometry.Gamma(512) *
                (scale + origin.MaximumMagnitude + bore.Frame.Origin.MaximumMagnitude + cone.Frame.Origin.MaximumMagnitude);
            if (!(modelRoundoff < tolerance / 16 && floor - start > 16 * tolerance && depth > 16 * tolerance) ||
                !ProvesDraftCylinderBand(outside, outer, fullOuter, start, end, true, origin, axis, tolerance) ||
                !ProvesDraftCylinderBand(inside, bore, fullBore, floor, end, false, origin, axis, tolerance) ||
                axis.Cross(roofPlane.Normal).Length * scale > modelRoundoff ||
                axis.Cross(basePlane.Normal).Length * scale > modelRoundoff ||
                axis.Cross(floorPlane.Normal).Length * scale > modelRoundoff)
                return null;

            // Check overlap at both end planes. Since the cone radius is affine in height,
            // strictly crossing circles at the two stations prove the same topology between them.
            var direction = new RoundedVector3d(axis);
            var datum = new RoundedVector3d(origin);
            var coneAxis = new RoundedVector3d(cone.Frame.ZAxis);
            var offset = (new RoundedVector3d(bore.Frame.Origin) - datum).Cross(direction).ScaledLength();
            var slip = (new RoundedVector3d(cone.Frame.Origin) - datum).Cross(direction).ScaledLength();
            var tilt = coneAxis.Cross(direction).ScaledLength().TightMultiply(scale).High;
            var room = ((RoundedInterval)tolerance).TightMultiply(8);
            if (!(offset.IsFinite && slip.High <= modelRoundoff && tilt <= modelRoundoff &&
                  offset.TightAdd(bore.Radius).TightAdd(room).High < outer.Radius) ||
                !Crosses(floor) || !Crosses(end))
                return null;

            foreach (var i in Enumerable.Range(0, _edges.Length))
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!TryBoundEdgeTrimGap(new(i), Math.Max(tolerance / 128, _edges[i].Tolerance / 2), out _, cancellationToken))
                    return null;
            }

            // Keep the held caps and wall carriers while detaching the two closed cells.
            // Only the drill's top disk is extended, above the unchanged stock roof.
            var stock = DetachDraftBoreCell([(outside, 0, false, false), (baseFace, 0, false, false), (roof, 0, false, false)]);
            var tool = DetachDraftBoreCell([(inside, 0, true, false), (floorFace, 0, true, false), (roof, 1, false, true)]);
            if (!stock.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !tool.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                ReadAxialBody(stock, null, tolerance, cancellationToken, allowCapRoundoff: true) is not { } axial)
                return null;
            var drafted = DraftAxialWalls(axial, new Dictionary<BrepFaceId, DraftedFaceSurface> { [new(0)] = draft },
                tolerance, cancellationToken);
            var extended = tool.OffsetFaces([new(2)], depth / 8, tolerance, cancellationToken);
            if (!drafted.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !extended.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return null;
            var result = Boolean(drafted, extended, BrepBooleanOperation.Difference, tolerance, cancellationToken);
            return ProvesDraftBoreOpening(result, origin, axis, end, floor, cone, bore, tolerance, cancellationToken)
                ? result : null;

            bool Crosses(double station)
            {
                var center = datum + direction * station;
                var ray = new RoundedVector3d(cone.Frame.Origin);
                var coneHeight = (center - ray).Dot(coneAxis);
                var radius = ((RoundedInterval)cone.RadiusAtOrigin).TightAdd(coneHeight.TightMultiply(cone.Slope));
                return radius.IsFinite &&
                    radius.TightSubtract(bore.Radius).TightAdd(room).High < offset.Low &&
                    offset.TightSubtract(bore.Radius).TightAdd(room).High < radius.Low &&
                    ((RoundedInterval)bore.Radius).TightSubtract(offset).TightAdd(room).High < radius.Low;
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException or InvalidOperationException)
        {
            return null;
        }
    }

    private bool TryReadOnlyRim(BrepLoopId id, out BrepEdgeId rim)
    {
        rim = default;
        var loop = GetLoop(id);
        if (loop.TrimCount != 1 || loop.GetTrim(0).Edge is not { } edge ||
            GetEdge(edge) is not { StartVertex: { } a, EndVertex: { } b, CurveLabel: Circle3d } || a != b)
            return false;
        rim = edge;
        return true;
    }

    private BrepFaceId? OtherFace(BrepFaceId face, BrepEdgeId edge)
    {
        if (GetRadialEdgeUses(edge) is not [var a, var b] || a.Face == b.Face)
            return null;
        return a.Face == face ? b.Face : b.Face == face ? a.Face : null;
    }

    private bool TryReadDraftDisk(BrepFaceId id, BrepEdgeId expected, out PlanarSurface3d plane)
    {
        var face = GetFace(id);
        plane = face.Plane!;
        return face is { Plane: not null, Loops.Length: 1 } && TryReadOnlyRim(face.Loops[0], out var rim) && rim == expected;
    }

    private bool ProvesDraftCylinderBand(BrepFaceId id, CylinderFaceLabel label, PeriodicBand band, double lower, double upper,
        bool exterior, Point3d origin, Vector3d axis, double reach)
    {
        var face = GetFace(id);
        if (!face.NurbsForm.LiesOnAnalyticSupport(new CylinderSurface3d(label.Frame, label.Radius)) ||
            label.Frame.ZAxis.Cross(axis).Length * Math.Max(1, upper - lower) > reach / 128)
            return false;
        var surface = band.Surface;
        var v = surface.ActiveSurfaceBounds.V;
        var lo = surface.CreateIsoCurveAtV(v.Min);
        var hi = surface.CreateIsoCurveAtV(v.Max);
        var s0 = lo.ControlPoints[0].GetSignedProjection(origin, axis);
        var s1 = hi.ControlPoints[0].GetSignedProjection(origin, axis);
        if (Math.Abs(Math.Min(s0, s1) - lower) > reach / 128 || Math.Abs(Math.Max(s0, s1) - upper) > reach / 128 ||
            !FullCircle(lo, s0) || !FullCircle(hi, s1))
            return false;
        var bounds = face.Surface.ActiveSurfaceBounds;
        var u = bounds.U.Evaluate(.37);
        var w = bounds.V.Evaluate(.43);
        var point = face.Surface.Evaluate(u, w);
        var radial = point.OffsetFrom(label.Frame.Origin);
        radial = radial.Subtract(label.Frame.ZAxis.Scale(radial.Dot(label.Frame.ZAxis)));
        if (!radial.TryNormalizeDirection(out var outward) || !face.Surface.TryEvaluateNormal(u, w, out var normal))
            return false;
        var side = normal.Dot(outward) * (ReadOutwardFaceUse(id).IsReversed ? -1 : 1);
        return exterior ? side > .99 : side < -.99;

        bool FullCircle(BSplineCurve row, double height)
        {
            foreach (var point in row.ControlPoints)
                if (Math.Abs(point.GetSignedProjection(origin, axis) - height) > reach / 128)
                    return false;
            var center = label.Frame.Origin.Along(axis, row.ControlPoints[0].OffsetFrom(label.Frame.Origin).Dot(axis));
            return ConicSectionForm.FromSpline(new Circle3d(label.Frame.Translate(center.OffsetFrom(label.Frame.Origin)), label.Radius), row)
                is { Angles.Length: >= Math.Tau - 1e-9 };
        }
    }

    private Brep DetachDraftBoreCell((BrepFaceId Face, int Loop, bool FlipSide, bool InvertLoop)[] selected)
    {
        var material = ReadMaterialSides(this);
        var vertices = new List<BrepVertex>();
        var edges = new List<BrepEdge>();
        var loops = new List<BrepLoop>();
        var faces = new List<BrepFace>();
        var sides = new List<BrepFaceUse>();
        var vertexIds = new Dictionary<BrepVertexId, BrepVertexId>();
        var edgeIds = new Dictionary<BrepEdgeId, BrepEdgeId>();
        foreach (var (id, slot, flip, invert) in selected)
        {
            var original = GetFace(id);
            var occurrence = material[id.Index]!.Value.IsReversed ^ flip;
            var boundary = GetLoop(original.Loops[slot]);
            var trims = new BrepTrim[boundary.TrimCount];
            for (var i = 0; i < trims.Length; i++)
            {
                var item = boundary.GetTrim(invert ? trims.Length - 1 - i : i);
                var source = item.Edge!.Value;
                if (!edgeIds.TryGetValue(source, out var edge))
                {
                    edge = new(edges.Count);
                    edgeIds.Add(source, edge);
                    var curve = GetEdge(source);
                    edges.Add(curve with { StartVertex = AddVertex(curve.StartVertex!.Value), EndVertex = AddVertex(curve.EndVertex!.Value) });
                }
                trims[i] = item with { Edge = edge, IsReversed = item.IsReversed ^ invert };
            }
            var loop = new BrepLoopId(loops.Count);
            loops.Add(new(trims));
            sides.Add(new(new(faces.Count), occurrence));
            faces.Add(original.WithLoops([loop], occurrence));
        }
        var outward = sides.Select(side => side with { IsReversed = !side.IsReversed }).ToArray();
        return new Brep(vertices.ToArray(), edges.ToArray(), loops.ToArray(), faces.ToArray(),
            [new(new(0), outward), new(new(1), sides.ToArray())], [new(true, [new(0)]), new(false, [new(1)])], Tolerance);

        BrepVertexId AddVertex(BrepVertexId source)
        {
            if (vertexIds.TryGetValue(source, out var found))
                return found;
            BrepVertexId vertex = new(vertices.Count);
            vertexIds.Add(source, vertex);
            vertices.Add(GetVertex(source));
            return vertex;
        }
    }

    private static bool ProvesDraftBoreOpening(Brep result, Point3d origin, Vector3d axis, double roof, double floor,
        ConeSurface3d cone, CylinderFaceLabel bore, double tolerance, CancellationToken cancellationToken)
    {
        if (!result.IsManifoldSolid || result.GetMaterialCensus() != (1, 0) ||
            !result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return false;
        var walls = new HashSet<BrepFaceId>();
        var drills = new HashSet<BrepFaceId>();
        for (var i = 0; i < result._faces.Length; i++)
        {
            var face = result._faces[i];
            BrepFaceId id = new(i);
            if (face is { SurfaceLabel: ConeFaceLabel, DraftedSurface.OriginalSupport: CylinderSurface3d } &&
                face.NurbsForm.LiesOnAnalyticSupport(cone))
                walls.Add(id);
            else if (face.SurfaceLabel is CylinderFaceLabel &&
                face.NurbsForm.LiesOnAnalyticSupport(new CylinderSurface3d(bore.Frame, bore.Radius)))
                drills.Add(id);
        }
        return walls.Count > 0 && drills.Count > 0 && HasNotch(roof) && HasNotch(floor);

        bool HasNotch(double station)
        {
            foreach (var face in result._faces)
            {
                if (ReadAxialCapPlane(face, tolerance, allowCapRoundoff: true) is not { } plane ||
                    Math.Abs(plane.Origin.GetSignedProjection(origin, axis) - station) > tolerance / 8 ||
                    plane.Normal.Cross(axis).Length > 1e-12)
                    continue;
                foreach (var loop in face.Loops)
                {
                    var adjacent = result.GetLoop(loop).Edges.ToArray().SelectMany(use => result.GetRadialEdgeUses(use.Edge).ToArray())
                        .Select(use => use.Face).ToHashSet();
                    if (adjacent.Overlaps(walls) && adjacent.Overlaps(drills))
                        return true;
                }
            }
            return false;
        }
    }
}
