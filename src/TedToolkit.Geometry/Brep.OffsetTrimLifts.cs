// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the lifting of an isolated lamina edge on its displaced face in offset/offset_geometry_creation.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private SplineSheetSide[]? TryReadOffsetSplineSides(BrepFace face)
    {
        try
        {
            return ReadSplineFaceSides(face, allowAnalyticForm: true);
        }
        catch (NotSupportedException)
        {
            return null;
        }
    }

    private bool HasSingularOffsetTrims()
    {
        foreach (var loop in _loops)
            if (loop.TrimCount != loop.Edges.Length || loop.Vertex.HasValue)
                return true;
        return false;
    }

    private Brep ReplaceRegularOffsetChart(BSplineSurface offset, IBrepFaceLabel? label, SplineSheetSide[]? rectangularSides,
        SurfaceBoundarySides collapsedSide = SurfaceBoundarySides.None, bool openSingularTrims = false, DetachedOffsetLineage? lineage = null)
    {
        if (rectangularSides is not null)
        {
            try
            {
                return ReplaceOffsetSplineChart(offset, label, rectangularSides);
            }
            catch (NotSupportedException)
            {
                // A side can follow an isocurve with a nonlinear rate or have a distinct spatial curve form.
            }
        }

        var face = _faces[0];
        var modeled = face.ModeledDomain;
        var bounds = offset.ActiveSurfaceBounds;
        if (face.NurbsForm.ActiveSurfaceBounds != bounds)
        {
            var trimDomain = new FaceUvRegion(this, face).Domain;
            if (!bounds.Contains(trimDomain.Min) || !bounds.Contains(trimDomain.Max))
            {
                if (collapsedSide == SurfaceBoundarySides.None || label is null)
                    throw new NotSupportedException("The new support does not contain the source UV trims.");
                return ClipOffsetTrimsAtPole(offset, label, collapsedSide, lineage);
            }
            if (modeled is { } original)
            {
                if (!original.TryIntersect(bounds, out var kept) || !(kept.Width > 0 && kept.Height > 0))
                    throw new NotSupportedException("The modeled rectangle has no surviving offset area.");
                modeled = kept;
            }
        }
        var mappedFace = new BrepFace(offset, face.Loops.ToArray(), face.FirstSideIsReversed, face.MassAttribute,
            modeled, label);
        var support = mappedFace.Surface;
        var vertices = new List<BrepVertex>(_vertices);
        var edges = new List<BrepEdge>(_edges);
        var loops = (BrepLoop[])_loops.Clone();
        var mappedVertices = new bool[_vertices.Length];
        var mappedEdges = new bool[_edges.Length];
        var openedPoles = new Dictionary<BrepVertexId, List<BrepVertexId>>();
        if (openSingularTrims)
            foreach (var loop in _loops)
                for (var i = 0; i < loop.TrimCount; i++)
                    if (loop.GetTrim(i).SingularVertex is { } pole && !openedPoles.ContainsKey(pole))
                        openedPoles.Add(pole, []);
        foreach (var loopId in face.Loops)
        {
            var source = _loops[loopId.Index];
            if (source.Vertex.HasValue)
                throw new NotSupportedException("The offset of a point loop has no authored UV boundary.");
            var trims = new BrepTrim[source.TrimCount];
            for (var i = 0; i < trims.Length; i++)
            {
                var trim = source.GetTrim(i);
                var uv = trim.ParameterCurve;
                var authored = new ParameterInterval(uv.DomainStart, uv.DomainEnd);
                if (trim.Edge is not { } id)
                {
                    if (!openSingularTrims || trim.SingularVertex is not { } pole)
                        throw new NotSupportedException("This offset needs a regular trim on each boundary.");
                    var rimParameters = ReadOffsetUv(uv, authored);
                    var rim = ComposeOffsetEdge(support, rimParameters, authored);
                    var rimAllowance = Math.Max(1e-12, Tolerance);
                    var start = Assign(pole, rim.Evaluate(authored.Min), rimAllowance);
                    var end = Assign(pole, rim.Evaluate(authored.Max), rimAllowance);
                    var rimId = new BrepEdgeId(edges.Count);
                    edges.Add(CertifyOffsetEdge(new(rim, authored, start, end), rim, rimParameters, support, rimAllowance));
                    trims[i] = new(rimId, null, trim.IsReversed, uv);
                    continue;
                }
                var original = _edges[id.Index];
                var edge = edges[id.Index];
                var interval = edge.Interval;
                var parameters = ReadOffsetUv(uv, interval);
                var allowance = Math.Max(1e-12, Math.Max(Tolerance, edge.Tolerance));
                double? certifiedGap = null;
                var spatial = mappedEdges[id.Index] ? (BSplineCurve)edge.Curve : ComposeOffsetEdge(support, parameters, interval);
                if (!mappedEdges[id.Index] && label is OffsetFaceDefinition && IsLaminaEdge(id) &&
                    TryCoalesceOffsetEndSpans(spatial, parameters, support, Math.Min(allowance, edge.Tolerance), out var lift) is { } repaired)
                {
                    spatial = repaired;
                    certifiedGap = lift;
                }
                var first = Assign(original.StartVertex, spatial.Evaluate(interval.Min), allowance);
                var last = Assign(original.EndVertex, spatial.Evaluate(interval.Max), allowance);
                edges[id.Index] = CertifyOffsetEdge(edge with { StartVertex = first, EndVertex = last }, spatial, parameters,
                    support, allowance, certifiedGap);
                mappedEdges[id.Index] = true;
                trims[i] = authored == interval ? trim : trim with { ParameterCurve = parameters };
            }
            loops[loopId.Index] = new(trims);
        }
        var radial = _authoredRadialUses;
        if (radial is not null && edges.Count != _edges.Length)
        {
            radial = (BrepEdgeUseReference[]?[])radial.Clone();
            Array.Resize(ref radial, edges.Count);
        }
        lineage?.Edges.AddRange(Enumerable.Repeat(-1, edges.Count - _edges.Length));
        return new([.. vertices], [.. edges], loops, [mappedFace], _shells, _regions, radial, tolerance: Tolerance);

        BrepVertexId Assign(BrepVertexId? vertex, Point3d point, double allowance)
        {
            if (vertex is not { } id)
                throw new NotSupportedException("A regular offset boundary requires endpoint vertices.");
            if (openedPoles.TryGetValue(id, out var images))
            {
                // Incident trims that met at the pole can now end at different points on the rim.
                foreach (var image in images)
                {
                    var rimGap = vertices[image.Index].Point.OffsetFrom(point).Length;
                    if (rimGap <= Math.Max(1e-12, Tolerance))
                    {
                        var moved = vertices[image.Index];
                        vertices[image.Index] = moved with { Tolerance = Math.Max(moved.Tolerance, rimGap) };
                        return image;
                    }
                }
                if (images.Count != 0)
                {
                    var added = new BrepVertexId(vertices.Count);
                    vertices.Add(_vertices[id.Index] with { Point = point });
                    if (lineage?.Vertices is { } origins)
                        origins.Add(origins[id.Index]);
                    images.Add(added);
                    return added;
                }
                images.Add(id);
            }
            var previous = vertices[id.Index];
            if (!mappedVertices[id.Index])
            {
                vertices[id.Index] = previous with { Point = point };
                mappedVertices[id.Index] = true;
                return id;
            }
            var gap = previous.Point.OffsetFrom(point).Length;
            if (gap > Math.Max(allowance, previous.Tolerance))
                throw new ArithmeticException("The offset edges no longer meet at a shared vertex.");
            vertices[id.Index] = previous with { Tolerance = Math.Max(previous.Tolerance, gap) };
            return id;
        }
    }

    private static BSplineCurve ReadOffsetUv(ICurve3d curve, ParameterInterval interval) =>
        BrepCurveGeometry.ReadExactAffineSpline(curve, new(curve.DomainStart, curve.DomainEnd))?.Reparameterize(interval) ??
        throw new NotSupportedException("A portable offset requires a finite UV spline.");

    private static BrepEdge CertifyOffsetEdge(BrepEdge edge, BSplineCurve spatial, BSplineCurve parameters,
        BSplineSurface support, double allowance, double? certifiedGap = null)
    {
        var gap = certifiedGap.GetValueOrDefault();
        if ((certifiedGap is null && !spatial.TryBoundLiftGap(parameters, support, out gap, edge.Interval,
                resolution: allowance, sufficientBound: allowance)) || !(gap <= allowance))
            throw new ArithmeticException("The offset edge could not be certified against its UV trim.");
        ICurve3d? label = edge.CurveLabel is Circle3d && spatial.TryReadOffsetCircle(allowance, out var circle, out _)
            ? circle : null;
        return edge with { Curve = spatial, CurveLabel = label, Tolerance = Math.Max(edge.Tolerance, gap) };
    }

    private static BSplineCurve ComposeOffsetEdge(BSplineSurface support, BSplineCurve parameters, ParameterInterval interval)
    {
        var trace = new CurveOnSurface(support, parameters);
        if (trace.TryExtractExactIsoparametricCurve(interval, out var section))
            return section;
        var (image, _) = support.ComposeHomogeneousTrim(parameters);
        if (!image.TryToBSplineCurve(out var curve))
            throw new ArithmeticException("The composed offset edge has no positive finite spline form.");
        if (curve.ControlPoints.IndexOfAnyExcept(curve.ControlPoints[0]) < 0)
            throw new NotSupportedException("The offset would collapse a nonrectangular boundary.");
        return curve;
    }

    private static BSplineCurve? TryCoalesceOffsetEndSpans(BSplineCurve spatial, BSplineCurve parameters, BSplineSurface support,
        double allowance, out double lift)
    {
        lift = default;
        if (!(allowance > 0 && double.IsFinite(allowance)) || !spatial.IsClamped ||
            spatial.DomainStart != parameters.DomainStart || spatial.DomainEnd != parameters.DomainEnd)
            return null;

        var startCut = ReadCut(first: true);
        var endCut = ReadCut(first: false);
        if (startCut is null && endCut is null)
            return null;

        try
        {
            var image = support.ComposeLaminaTrimWithoutRoundedEndCuts(parameters, startCut, endCut);
            if (!image.TryToBSplineCurve(out var repaired) || !repaired.IsClamped || repaired.DomainStart != spatial.DomainStart ||
                repaired.DomainEnd != spatial.DomainEnd)
                return null;

            // Keep the held endpoints even where evaluating the adjacent cell rounds differently.
            if (repaired.ControlPoints[0] != spatial.ControlPoints[0])
                repaired = repaired.WithControlPoint(0, spatial.ControlPoints[0]);
            if (repaired.ControlPoints[^1] != spatial.ControlPoints[^1])
                repaired = repaired.WithControlPoint(repaired.ControlPoints.Length - 1, spatial.ControlPoints[^1]);
            var range = new ParameterInterval(spatial.DomainStart, spatial.DomainEnd);
            return repaired.TryBoundLiftGap(parameters, support, out lift, range, resolution: allowance,
                sufficientBound: allowance) && lift <= allowance ? repaired : null;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return null;
        }

        double? ReadCut(bool first)
        {
            var degree = spatial.Degree;
            var terminal = first ? spatial.DomainStart : spatial.DomainEnd;
            var cut = first ? spatial.Knots[degree + 1] : spatial.Knots[^(degree + 2)];
            var span = spatial.DomainEnd - spatial.DomainStart;
            var clockRoundoff = CertifiedGeometry.Gamma(32) * span;
            if (!(spatial.DomainStart < cut && cut < spatial.DomainEnd && Math.Abs(cut - terminal) <= clockRoundoff) ||
                parameters.Knots.Contains(cut) || SplineBasis.ReadKnotMultiplicity(spatial.Knots, cut) < degree)
                return null;

            // Positive weights put the terminal Bezier span in the hull of these controls.
            var controls = first ? spatial.ControlPoints[..(degree + 1)] : spatial.ControlPoints[^(degree + 1)..];
            var anchor = first ? controls[0] : controls[^1];
            var pointRoundoff = Math.Min(allowance / 64, CertifiedGeometry.Gamma(128) * (1 + anchor.MaximumMagnitude));
            var reference = new RoundedVector3d(anchor);
            foreach (var control in controls)
                if (!((new RoundedVector3d(control) - reference).ScaledLength().High <= pointRoundoff))
                    return null;
            return cut;
        }
    }
}
