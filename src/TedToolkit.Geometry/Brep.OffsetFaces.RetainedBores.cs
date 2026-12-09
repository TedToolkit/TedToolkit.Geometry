// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts a retained cylindrical seam in SolidCore's offset/offset_faces.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryOffsetRetainedBoreCaps(ReadOnlySpan<BrepFaceId> selection, bool[] stationary, double distance,
        double tolerance, CancellationToken cancellationToken, SupportOffsetLineage? lineage)
    {
        var checkedTolerance = Math.Min(tolerance, Tolerance);
        if (selection.Length > 2 || _faces.Length < 6 || !(checkedTolerance > 0) ||
            _faces[selection[0].Index].Loops.Length != 2 ||
            !CanReadPrismTopology() || GetPrismOrigin() is not { } origin || GetEdgeVertexBoxSize() is not { } size)
            return null;

        try
        {
            if (!TryGetPrismPlane(_faces[selection[0].Index], out var plane, out _) ||
                !Frame3d.TryCreateFromStep(origin, plane.ZAxis, plane.XAxis, out var frame))
                return null;
            var proofTolerance = Math.Min(size * 1e-10, checkedTolerance / 128);
            if (ReadPrismGeometry(frame, size, proofTolerance, cancellationToken) is not { } prism ||
                prism.Region.Holes.Length != 1 || prism.Region.Outer.Segments.Any(segment => segment is not ProfileLine) ||
                selection.Length != (stationary[prism.LowerFace.Index] ? 0 : 1) +
                    (stationary[prism.UpperFace.Index] ? 0 : 1))
                return null;
            var pairWork = prism.PairWork;
            if (!HasSeparatedPrismMaterial(prism.Region, 16 * prism.Corridor, ref pairWork) ||
                PrismCircle(prism.Region.Holes[0].Segments.AsSpan(), 8 * proofTolerance) is not { } circle)
                return null;

            var measured = WithTolerance(checkedTolerance);
            if (measured.ReadRetainedBore(prism.LowerFace, prism.UpperFace) is not { } bore ||
                !measured.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return null;

            var originalBore = _faces[bore.Index];
            var center = frame.ToWorld(new Point3d(circle.Center.X, circle.Center.Y, prism.Lower));
            var cylinder = originalBore.SurfaceLabel is CylinderFaceLabel authored
                ? new CylinderSurface3d(authored.Frame, authored.Radius)
                : new CylinderSurface3d(frame.Translate(center.OffsetFrom(frame.Origin)), circle.Radius);
            var lowerShift = stationary[prism.LowerFace.Index] ? 0 : -distance;
            var upperShift = stationary[prism.UpperFace.Index] ? 0 : distance;
            var maxShift = Math.Max(Math.Abs(lowerShift), Math.Abs(upperShift));
            var axis = frame.ZAxis;
            var height = prism.Upper - prism.Lower;
            var gradient = (upperShift - lowerShift) / height;
            var newHeight = (prism.Upper + upperShift) - (prism.Lower + lowerShift);
            var mappingBudget = checkedTolerance / 32;
            var roundoff = 256 * PrismRoundoff * (1 + origin.MaximumMagnitude + size + maxShift) * (1 + Math.Abs(gradient));
            if (!(newHeight > 16 * prism.Corridor && double.IsFinite(newHeight) && 1 + gradient > 0 &&
                maxShift > roundoff && prism.Corridor * Math.Abs(gradient) + roundoff < mappingBudget) ||
                cylinder.Frame.ZAxis.Cross(axis).Length * maxShift + roundoff >= mappingBudget ||
                !originalBore.Surface.LiesOnAnalyticSupport(cylinder))
                return null;

            for (var i = 0; i < _faces.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var face = _faces[i];
                if (face.MassAttribute is not null || face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
                    face.ScrewSweepDefinition is not null || face.DraftedSurface is not null ||
                    face.SurfaceLabel is not (null or LinearExtrusionFaceLabel) &&
                    (i != bore.Index || face.SurfaceLabel is not CylinderFaceLabel))
                    return null;
                if (i == bore.Index || i == prism.LowerFace.Index || i == prism.UpperFace.Index)
                    continue;
                if (!TryGetPrismPlane(face, out var wall, out var wallError) ||
                    Math.Abs(wall.ZAxis.Dot(axis)) * maxShift + wallError + roundoff >= mappingBudget)
                    return null;
            }

            // A certified axial prism keeps its wall supports under a positive axial stretch.
            // Apply exact cap translations separately, leaving the two UV copies of the seam on their authored clocks.
            var lowerPoint = frame.Origin.Along(axis, prism.Lower);
            var translation = lowerShift - gradient * lowerPoint.OffsetFrom(default).Dot(axis);
            var wallMap = new Transform3d(default(Point3d).Along(axis, translation),
                new Vector3d(1, 0, 0).Add(axis.Scale(gradient * axis.X)),
                new Vector3d(0, 1, 0).Add(axis.Scale(gradient * axis.Y)),
                new Vector3d(0, 0, 1).Add(axis.Scale(gradient * axis.Z)));
            var maps = new[]
            {
                wallMap, Transform3d.Identity.Translate(axis.Scale(lowerShift)), Transform3d.Identity.Translate(axis.Scale(upperShift))
            };
            var result = MapRetainedBorePrism(prism, bore, maps, cancellationToken);
            if (result is null || !result._faces[bore.Index].Surface.LiesOnAnalyticSupport(cylinder) ||
                !result.WithTolerance(checkedTolerance).CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return null;

            lineage?.Set(Enumerable.Range(0, _faces.Length).Select(index => new[] { index }).ToArray(),
                Enumerable.Range(0, _edges.Length).Select(index => new[] { index }).ToArray());
            return result;
        }
        catch (Exception error) when (IsPrismRefusal(error))
        {
            return null;
        }
    }

    private BrepFaceId? ReadRetainedBore(BrepFaceId lower, BrepFaceId upper)
    {
        if (!TryReadRim(lower, out var lowerRim, out var bore) ||
            !TryReadRim(upper, out var upperRim, out var upperBore) || bore != upperBore)
            return null;
        var wall = GetFace(bore);
        var band = ReadPeriodicBand(wall, lowerRim) ?? ReadRetainedBoreTrimWindow(wall, lowerRim, upperRim);
        if (band is null || band.FarRim.Edge != upperRim)
            return null;
        var seam = GetRadialEdgeUses(band.Seam);
        return seam.Length == 2 && seam[0].Face == bore && seam[1].Face == bore && seam[0].IsUpper != seam[1].IsUpper
            ? bore : null;

        bool TryReadRim(BrepFaceId cap, out BrepEdgeId rim, out BrepFaceId wall)
        {
            rim = default;
            wall = default;
            var face = GetFace(cap);
            if (face.Loops.Length != 2 || GetLoop(face.Loops[1]) is not { TrimCount: 1 } hole || hole.Edges.Length != 1)
                return false;
            rim = hole.Edges[0].Edge;
            if (GetEdge(rim) is not { StartVertex: { } start, EndVertex: { } end } || start != end)
                return false;
            var uses = GetRadialEdgeUses(rim);
            if (uses.Length != 2 || uses[0].Face == uses[1].Face || uses[0].Face != cap && uses[1].Face != cap)
                return false;
            wall = uses[0].Face == cap ? uses[1].Face : uses[0].Face;
            return true;
        }
    }

    private PeriodicBand? ReadRetainedBoreTrimWindow(BrepFace face, BrepEdgeId lowerRim, BrepEdgeId upperRim)
    {
        if (face.Loops.Length != 1 || face.ProceduralBlend is not null || face.ProceduralSweep is not null)
            return null;
        var loop = GetLoop(face.Loops[0]);
        if (loop.Edges.Length != 4 || loop.TrimCount != 4)
            return null;
        var surface = face.Surface;
        var axialU = surface.DegreeU == 1 && surface.ControlPointCountU == 2 && surface.DegreeV > 1;
        if (!axialU && !(surface.DegreeV == 1 && surface.ControlPointCountV == 2 && surface.DegreeU > 1))
            return null;
        var domain = surface.ActiveSurfaceBounds;
        var axial = axialU ? domain.U : domain.V;
        if (!ReadStation(lowerRim, out var a) || !ReadStation(upperRim, out var b) ||
            a == b || !axial.Contains(a) || !axial.Contains(b))
            return null;
        var interval = new ParameterInterval(Math.Min(a, b), Math.Max(a, b));
        if (interval == axial)
            return null;

        // A through-cut can retain the cutter's larger carrier. Restrict only the proof
        // rectangle to the two authored rim stations, leaving its whole periodic axis in place.
        var window = axialU ? new Bounds2d(interval, domain.V) : new Bounds2d(domain.U, interval);
        var restricted = new BrepFace(surface, face.Loops.ToArray(), face.FirstSideIsReversed, modeledDomain: window);
        var proofUses = loop.Edges.ToArray();
        var replaced = false;
        var clockTolerance = 1e-12 * Math.Max(1, Math.Max(window.Width, window.Height));
        for (var i = 0; i < proofUses.Length; i++)
        {
            var use = proofUses[i];
            if (use.Edge != lowerRim && use.Edge != upperRim ||
                use.ParameterCurve is not (HomogeneousBSplineCurve2d or BoundedUvCurve { Source: HomogeneousBSplineCurve2d }))
                continue;
            var trim = use.ParameterCurve;
            var range = new ParameterInterval(trim.DomainStart, trim.DomainEnd);
            if (!GetEdge(use.Edge).Interval.HasSameBounds(range) ||
                BrepCurveGeometry.ReadExactAffineSpline(trim, range) is not { } authored)
                return null;

            // An imprinted rim can carry an affine chart line in a rational basis.
            // Bound its difference from that line over the entire authored edge clock.
            var first = trim.Evaluate(range.Min);
            var last = trim.Evaluate(range.Max, SplineKnotSide.Left);
            var line = new LineSegment3d(first, last).ToBSplineCurve().Reparameterize(range);
            if (!authored.FitsAlignedCurve(line, clockTolerance))
                return null;
            proofUses[i] = use with { ParameterCurve = line };
            replaced = true;
        }
        if (!replaced)
            return ReadPeriodicBand(restricted, lowerRim);

        // Only the proof consumes the line representation. Keep the source pcurves for the offset.
        var proofLoops = (BrepLoop[])_loops.Clone();
        proofLoops[face.Loops[0].Index] = new(proofUses);
        var proof = new Brep(_vertices, _edges, proofLoops, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
        return proof.ReadPeriodicBand(restricted, lowerRim);

        bool ReadStation(BrepEdgeId rim, out double station)
        {
            station = double.NaN;
            foreach (var use in loop.Edges)
            {
                if (use.Edge != rim)
                    continue;
                if (double.IsFinite(station))
                    return false;
                var start = EvaluateParameterCurve(use, 0);
                var end = EvaluateParameterCurve(use, 1);
                station = axialU ? start.X : start.Y;
                if (!double.IsFinite(station) || station != (axialU ? end.X : end.Y))
                    return false;
            }
            return double.IsFinite(station);
        }
    }

    private Brep? MapRetainedBorePrism(PrismGeometry prism, BrepFaceId bore, Transform3d[] maps,
        CancellationToken cancellationToken)
    {
        var edgeStations = new int[_edges.Length];
        var vertexStations = new int[_vertices.Length];
        if (!MarkCap(prism.LowerFace, 1) || !MarkCap(prism.UpperFace, 2))
            return null;

        var vertices = (BrepVertex[])_vertices.Clone();
        for (var i = 0; i < vertices.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (vertexStations[i] == 0 || vertices[i].MassAttribute is not null)
                return null;
            var map = maps[vertexStations[i]];
            if (map != Transform3d.Identity)
                vertices[i] = vertices[i] with { Point = MapPoint(map, vertices[i].Point) };
        }

        var edges = (BrepEdge[])_edges.Clone();
        for (var i = 0; i < edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = edges[i];
            if (edge.MassAttribute is not null || edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
                edgeStations[i] == 0 && vertexStations[start.Index] == vertexStations[end.Index])
                return null;
            var map = maps[edgeStations[i]];
            if (map == Transform3d.Identity)
                continue;
            var label = edge.CurveLabel is Line3d line ? MapCurve(line, map) : MapEdgeLabel(edge.CurveLabel, map);
            if (edge.CurveLabel is not null && label?.GetType() != edge.CurveLabel.GetType())
                return null;
            edges[i] = edge with { Curve = MapCurve(edge.Curve, map), CurveLabel = label };
        }

        var faces = (BrepFace[])_faces.Clone();
        for (var i = 0; i < faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var map = maps[i == prism.LowerFace.Index ? 1 : i == prism.UpperFace.Index ? 2 : 0];
            if (map == Transform3d.Identity)
                continue;
            var face = faces[i];
            var moved = MapFace(face, map, reverse: false);
            if (i == bore.Index && face.SurfaceLabel is CylinderFaceLabel cylinder)
                moved = moved.WithSurfaceLabel(cylinder);
            if (face.SurfaceLabel is not null && moved.SurfaceLabel?.GetType() != face.SurfaceLabel.GetType())
                return null;
            faces[i] = moved;
        }
        return new(vertices, edges, _loops, faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);

        bool MarkCap(BrepFaceId id, int station)
        {
            foreach (var loop in GetFace(id).Loops)
            foreach (var use in GetLoop(loop).Edges)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (edgeStations[use.Edge.Index] != 0 ||
                    GetEdge(use.Edge) is not { StartVertex: { } start, EndVertex: { } end } ||
                    !MarkVertex(start) || !MarkVertex(end))
                    return false;
                edgeStations[use.Edge.Index] = station;
            }
            return true;

            bool MarkVertex(BrepVertexId vertex)
            {
                var prior = vertexStations[vertex.Index];
                if (prior != 0 && prior != station)
                    return false;
                vertexStations[vertex.Index] = station;
                return true;
            }
        }
    }
}