// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts manifold face selection and region assembly from boolean/merge/p4.rs for coaxial complete bands.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record AxialBand(BrepFaceId Face, PeriodicBand Band)
    {
        internal double VAt(ParameterInterval axial, double height)
        {
            var fraction = (height - axial.Min) / axial.Length;
            var domain = Band.Surface.ActiveSurfaceBounds.V;
            return domain.Clamp(domain.Evaluate(Band.ContactRow == 0 ? fraction : 1 - fraction));
        }

        internal BSplineCurve Section(ParameterInterval axial, double height) => Band.Surface.CreateIsoCurveAtV(VAt(axial, height));
    }

    private sealed record AxialCap(BrepFaceId Face, PlanarSurface3d Plane, double Height);

    private sealed record AxialBody(Brep Body, Frame3d Axis, AxialCap Lower, AxialCap Upper, AxialBand[] Walls)
    {
        internal ParameterInterval Interval => new(Lower.Height, Upper.Height);
    }

    private static Brep? TryCombineCoincidentAxialBands(Brep first, Brep second, BrepBooleanOperation operation,
        double tolerance, CancellationToken cancellationToken, ShellLineage? lineage = null)
    {
        if (ReadAxialBody(first, null, tolerance, cancellationToken) is not { } a ||
            ReadAxialBody(second, a.Axis, tolerance, cancellationToken) is not { } b)
            return null;
        var left = a.Interval;
        var right = b.Interval;
        var from = Math.Max(left.Min, right.Min);
        var to = Math.Min(left.Max, right.Max);
        if (from - to > tolerance)
            return null;
        if (!(to - from > tolerance) || a.Walls.Length != b.Walls.Length)
            return TryCombineAxialMeridians(a, b, operation, tolerance, cancellationToken, lineage);

        // With a common angular basis and affine axial weights, equal end sections certify the entire shared band.
        var shifted = new bool[a.Walls.Length];
        for (var i = 0; i < a.Walls.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var wallA = a.Walls[i];
            var wallB = b.Walls[i];
            var tail = wallB.Section(right, from);
            var head = wallB.Section(right, to);
            var low = wallA.Section(left, from);
            var high = wallA.Section(left, to);
            if (MatchSections(low, high, tail, head))
                continue;
            var anchor = low.Evaluate(low.DomainStart);
            if (AlignPointsAroundAxis(a.Axis, tail.Evaluate(tail.DomainStart), anchor, tolerance) is { } rotation &&
                MatchSections(low, high, MapSpline(rotation, tail), MapSpline(rotation, head)))
            {
                shifted[i] = true;
                continue;
            }
            if (!MatchRestartedSections(low, high, tail, head, anchor))
                return TryCombineAxialMeridians(a, b, operation, tolerance, cancellationToken, lineage);
            shifted[i] = true;
        }

        switch (operation)
        {
            case BrepBooleanOperation.Intersection:
                return SelectSpan(new(from, to), lowerFromSecond: right.Min - left.Min > tolerance, upperFromSecond: left.Max - right.Max > tolerance);
            case BrepBooleanOperation.Difference:
                var lower = from - left.Min > tolerance ? SelectSpan(new(left.Min, from), lowerFromSecond: false, upperFromSecond: true) : null;
                var upper = left.Max - to > tolerance ? SelectSpan(new(to, left.Max), lowerFromSecond: true, upperFromSecond: false) : null;
                if (lower is null || upper is null)
                    return lower ?? upper ?? CreateEmptyBody(tolerance);
                if (shifted.Contains(true))
                    lineage = null;
                lineage?.ReadAxialSlices(a, b);
                return AssembleBooleanBoundary(lower, upper, Exterior(lower), Exterior(upper), [], tolerance, cancellationToken,
                    lineage: lineage);
            case BrepBooleanOperation.Union:
                if (left.Contains(right.Min, tolerance) && left.Contains(right.Max, tolerance))
                    return first;
                if (right.Contains(left.Min, tolerance) && right.Contains(left.Max, tolerance))
                    return second;
                var extension = right.Min < left.Min ? new ParameterInterval(right.Min, left.Min) : new(left.Max, right.Max);
                var added = SliceAxialBody(b, extension, cancellationToken);
                return TryCombineSplineBoundaryContacts(first, added, BrepBooleanOperation.Union, tolerance, cancellationToken);
            default:
                throw new ArgumentOutOfRangeException(nameof(operation));
        }

        bool MatchSections(BSplineCurve low, BSplineCurve high, BSplineCurve tail, BSplineCurve head) =>
            low.FitsAlignedCurve(tail, tolerance) && high.FitsAlignedCurve(head, tolerance) ||
            low.FitsAlignedCurve(tail.Reverse(), tolerance) && high.FitsAlignedCurve(head.Reverse(), tolerance);

        bool MatchRestartedSections(BSplineCurve low, BSplineCurve high, BSplineCurve tail, BSplineCurve head, Point3d anchor)
        {
            var rim = new BrepEdge(tail, new(tail.DomainStart, tail.DomainEnd), null, null);
            if (FindInteriorRimParameter(rim, anchor, tolerance) is not { } parameter)
                return false;
            try
            {
                return MatchSections(low, high, tail.MoveSeam(parameter), head.MoveSeam(parameter));
            }
            catch (Exception error) when (error is InvalidOperationException or ArithmeticException)
            {
                return false;
            }
        }

        Brep SelectSpan(ParameterInterval span, bool lowerFromSecond, bool upperFromSecond)
        {
            var selected = SliceAxialBody(a, span, cancellationToken);
            if ((!lowerFromSecond && !upperFromSecond) || !shifted.Contains(true))
                return selected;
            var vertices = selected._vertices.ToList();
            var cuts = new Dictionary<BrepEdgeId, List<(double Parameter, BrepVertexId Vertex)>>();
            for (var i = 0; i < shifted.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!shifted[i])
                    continue;
                if (lowerFromSecond)
                    AddCut(a.Walls[i].Band.ContactRim.Edge, b.Walls[i].Section(right, span.Min));
                if (upperFromSecond)
                    AddCut(a.Walls[i].Band.FarRim.Edge, b.Walls[i].Section(right, span.Max));
            }
            return selected.ApplyBoundarySplits([.. vertices], cuts, cancellationToken, preserveMatchedTrimParameters: true).Body;

            void AddCut(BrepEdgeId id, BSplineCurve section)
            {
                // A cap contributed by the secondary operand retains its original meridian endpoint.
                var edge = selected.GetEdge(id);
                var point = section.Evaluate(section.DomainStart);
                if (FindInteriorRimParameter(edge, point, tolerance) is not { } parameter)
                    throw new NotSupportedException("The secondary seam does not lie inside the selected axial rim.");
                var vertex = new BrepVertexId(vertices.Count);
                vertices.Add(new(edge.Curve.Evaluate(parameter)) { Tolerance = Math.Max(edge.Tolerance, tolerance) });
                cuts.Add(id, [(parameter, vertex)]);
            }
        }

        static BrepFaceUse[] Exterior(Brep body) => ReadMaterialSides(body).Select(side => side!.Value with
        {
            IsReversed = !side.Value.IsReversed,
        }).ToArray();
    }

    private static AxialBody? ReadAxialBody(Brep body, Frame3d? chart, double tolerance, CancellationToken cancellationToken,
        bool allowCapRoundoff = false)
    {
        if (body._faces.Length is < 3 or > 4 || body.GetMaterialCensus() != (1, 0) ||
            body._faces.Any(face => face.MassAttribute.HasValue || face.ProceduralBlend is not null || face.ProceduralSweep is not null) ||
            body._edges.Any(edge => edge.MassAttribute.HasValue || edge.CurveLabel is not (null or Circle3d)) ||
            body._vertices.Any(vertex => vertex.MassAttribute.HasValue))
            return null;

        var caps = new List<(BrepFaceId Face, PlanarSurface3d Plane)>();
        var supports = new Dictionary<BrepFaceId, Frame3d>();
        for (var i = 0; i < body._faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = body._faces[i];
            if (ReadAxialCapPlane(face, tolerance, allowCapRoundoff) is { } plane)
            {
                caps.Add((new(i), plane));
                continue;
            }
            var support = face.Surface.RecognizeAnalyticSupport(0);
            var frame = support switch
            {
                CylinderSurface3d cylinder => (Frame3d?)cylinder.Frame,
                ConeSurface3d cone => cone.Frame,
                _ => null,
            };
            if (frame is not { } found)
                return null;
            supports.Add(new(i), found);
            chart ??= found;
        }
        if (chart is not { } axis || caps.Count != 2 || supports.Count == 0)
            return null;
        var a = ReadCap(caps[0]);
        var b = ReadCap(caps[1]);
        if (a is null || b is null || !(Math.Abs(a.Height - b.Height) > tolerance))
            return null;
        var lower = a.Height < b.Height ? a : b;
        var upper = a.Height < b.Height ? b : a;
        if (ReadRims(lower.Face) is not { } bottom || ReadRims(upper.Face) is not { } top ||
            bottom.Length != supports.Count || top.Length != supports.Count)
            return null;
        var seen = new HashSet<BrepFaceId>();
        var farRims = new HashSet<BrepEdgeId>();
        var bands = new AxialBand[bottom.Length];
        for (var i = 0; i < bottom.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var uses = body.GetRadialEdgeUses(bottom[i]);
            if (uses.Length != 2 || uses[0].Face == uses[1].Face || uses[0].Face != lower.Face && uses[1].Face != lower.Face)
                return null;
            var wall = uses[0].Face == lower.Face ? uses[1].Face : uses[0].Face;
            if (!seen.Add(wall) || !supports.TryGetValue(wall, out var frame) || frame.ZAxis.Cross(axis.ZAxis).Length > 1e-12 ||
                frame.Origin.OffsetFrom(axis.Origin).Cross(axis.ZAxis).Length > tolerance ||
                body.ReadPeriodicBand(body.GetFace(wall), bottom[i]) is not { } band || band.FarRim.Edge != top[i] ||
                !farRims.Add(band.FarRim.Edge) || !HasAffineStations(band))
                return null;
            bands[i] = new(wall, band);
        }
        return new(body, axis, lower, upper, bands);

        double Height(Point3d point) => point.OffsetFrom(axis.Origin).Dot(axis.ZAxis);

        AxialCap? ReadCap((BrepFaceId Face, PlanarSurface3d Plane) cap)
        {
            var height = Height(cap.Plane.Origin);
            return double.IsFinite(height) && cap.Plane.AxisU.TryNormalizeDirection(out var u) &&
                cap.Plane.AxisV.TryNormalizeDirection(out var v) && u.Cross(v).TryNormalizeDirection(out var n) &&
                n.Cross(axis.ZAxis).Length <= 1e-12 ? new(cap.Face, cap.Plane, height) : null;
        }

        BrepEdgeId[]? ReadRims(BrepFaceId face)
        {
            var loops = body.GetFace(face).Loops;
            var rims = new BrepEdgeId[loops.Length];
            for (var i = 0; i < rims.Length; i++)
            {
                var loop = body.GetLoop(loops[i]);
                if (loop.TrimCount != 1 || loop.GetTrim(0).Edge is not { } rim)
                    return null;
                rims[i] = rim;
            }
            return rims;
        }

        bool HasAffineStations(PeriodicBand band)
        {
            var surface = band.Surface;
            var weights = surface.Weights;
            for (var i = 0; i < surface.ControlPoints.Length; i += 2)
            {
                if ((!weights.IsEmpty && weights[i] != weights[i + 1]) ||
                    !(Math.Abs(Height(surface.ControlPoints[i + band.ContactRow]) - lower.Height) <= .1 * tolerance) ||
                    !(Math.Abs(Height(surface.ControlPoints[i + 1 - band.ContactRow]) - upper.Height) <= .1 * tolerance))
                    return false;
            }
            return true;
        }
    }

    private static PlanarSurface3d? ReadAxialCapPlane(BrepFace face, double tolerance, bool allowCapRoundoff)
    {
        var plane = face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.Surface, relativeTolerance: 0);
        if (plane is null && allowCapRoundoff &&
            face.Surface is { DegreeU: 1, DegreeV: 1, ControlPointCountU: 2, ControlPointCountV: 2 } &&
            face.Surface.Weights.IsEmpty &&
            TryReadPlanarWallSupport(face.Surface, out var boundedCap, out _, out var deviation) &&
            deviation <= tolerance / 64)
            return boundedCap;
        return plane;
    }

    private static Brep SliceAxialBody(AxialBody source, ParameterInterval interval, CancellationToken cancellationToken) =>
        source.Interval == interval ? source.Body : RebuildAxialBands(source, interval, cancellationToken);

    private static Brep RebuildAxialBands(AxialBody source, ParameterInterval interval, CancellationToken cancellationToken,
        IReadOnlyDictionary<BrepFaceId, DraftedFaceSurface>? draftedWalls = null)
    {
        var body = source.Body;
        var vertices = body._vertices.ToArray();
        var edges = body._edges.ToArray();
        var loops = body._loops.ToArray();
        var faces = body._faces.ToArray();
        foreach (var wall in source.Walls)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var band = wall.Band;
            var draft = draftedWalls?.GetValueOrDefault(wall.Face);
            if (interval == source.Interval && draft is null)
                continue;
            var domain = new Bounds2d(band.Surface.ActiveSurfaceBounds.U,
                new(wall.VAt(source.Interval, interval.Min), wall.VAt(source.Interval, interval.Max)));
            var form = draft?.Form;
            if (form is not null && band.Swapped)
                form = form.SwapUV();
            var surface = (form ?? band.Surface).Extract(domain);
            var bottomShift = band.ContactRow == 0 ? interval.Min - source.Lower.Height : interval.Max - source.Upper.Height;
            var topShift = band.ContactRow == 0 ? interval.Max - source.Upper.Height : interval.Min - source.Lower.Height;
            var start = RestrictRim(band.Bottom, surface, domain.V.Min, bottomShift);
            var end = RestrictRim(band.Top, surface, domain.V.Max, topShift);
            var seam = body.GetEdge(band.Seam);
            var line = new LineSegment3d(vertices[start.Index].Point, vertices[end.Index].Point).ToBSplineCurve().Reparameterize(seam.Interval);
            edges[band.Seam.Index] = seam with { Curve = line, StartVertex = start, EndVertex = end };
            var original = body.GetFace(wall.Face);
            var loop = original.Loops[0];
            loops[loop.Index] = new(body.CreatePeriodicBandTrims(surface, band.Swapped, band.Bottom, band.Top, band.Seam, seam.Interval));
            var rebuilt = new BrepFace(band.Swapped ? surface.SwapUV() : surface, [loop], original.FirstSideIsReversed,
                original.MassAttribute, surfaceLabel: draft?.Support switch
                {
                    CylinderSurface3d cylinder => new CylinderFaceLabel(cylinder.Frame, cylinder.Radius),
                    ConeSurface3d cone => new ConeFaceLabel(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians),
                    _ => original.SurfaceLabel,
                });
            var definition = draft ?? original.DraftedSurface;
            faces[wall.Face.Index] = definition is null ? rebuilt : rebuilt.WithDraftedSurface(definition);
        }
        PlaceCap(source.Lower, interval.Min);
        PlaceCap(source.Upper, interval.Max);
        var sliced = new Brep(vertices, edges, loops, faces, body._shells, body._regions, tolerance: body.Tolerance);
        if (sliced.CheckTopology(cancellationToken).Length != 0)
            throw new InvalidOperationException("The axial sections did not form a valid manifold boundary.");
        return sliced;

        BrepVertexId RestrictRim(PeriodicBandRim rim, BSplineSurface surface, double station, double shift)
        {
            var original = body.GetEdge(rim.Edge);
            var edge = WithPeriodicRimCurve(original, rim, surface, station);
            var point = edge.Curve.Evaluate(edge.Interval.Min);
            if (original.CurveLabel is Circle3d circle)
            {
                var frame = circle.Frame.Translate(source.Axis.ZAxis.Scale(shift));
                edge = edge with { CurveLabel = new Circle3d(frame, point.OffsetFrom(frame.Origin).Length) };
            }
            var vertex = edge.StartVertex!.Value;
            edges[rim.Edge.Index] = edge;
            vertices[vertex.Index] = vertices[vertex.Index] with { Point = point };
            return vertex;
        }

        void PlaceCap(AxialCap cap, double station)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = body.GetFace(cap.Face);
            var plane = new PlanarSurface3d(cap.Plane.Origin.Along(source.Axis.ZAxis, station - cap.Height), cap.Plane.AxisU, cap.Plane.AxisV);
            var bounds = face.Surface.ActiveSurfaceBounds;
            foreach (var id in face.Loops)
            {
                var trim = body.GetLoop(id).GetTrim(0);
                var edge = trim.Edge!.Value;
                var curve = body.ProjectControlBoundary(edges[edge.Index], plane, bounds, edge);
                foreach (var uv in curve.ControlPoints)
                    bounds = bounds.Include(new(uv.X, uv.Y));
                loops[id.Index] = new(new[] { trim with { ParameterCurve = curve } });
            }
            faces[cap.Face.Index] = new(plane, bounds, face.Loops.ToArray(), face.FirstSideIsReversed, face.MassAttribute);
        }
    }
}
