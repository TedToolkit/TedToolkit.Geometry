// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/split.rs::{cut_face,split_faces}.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Splits selected faces where they cross a series of bounded tools.</summary>
    /// <param name="faces">A nonempty sequence of distinct face IDs in this snapshot.</param>
    /// <param name="tools">A nonempty sequence of plane, cylinder, or spline surfaces and their finite parameter rectangles.
    /// Cylinder U is in radians and V is axial distance.</param>
    /// <param name="cancellationToken">Cancels the section queries and the topology edits.</param>
    /// <returns>The edited snapshot and the number of additional faces for each input ID, or <see langword="null"/>
    /// when no selected face was divided.</returns>
    /// <remarks>Each tool cuts the descendants left by the previous tools. Four finite plane tools that each leave
    /// one wholly interior section can form a single closed loop on an unlabeled spline sheet with one face and one loop.
    /// Transverse sections use the original support and trim its topology. This snapshot stays available after success,
    /// failure, or cancellation.</remarks>
    /// <exception cref="ArgumentException">The face or tool selection is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A face ID or tool rectangle is outside the supported range.</exception>
    /// <exception cref="NotSupportedException">A tool surface or section topology is unsupported.</exception>
    /// <exception cref="ArithmeticException">A section cannot be represented at the available precision.</exception>
    /// <exception cref="InvalidOperationException">The section could not be assigned to a unique face fragment.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public (Brep Body, ImmutableArray<int> AdditionalFaces)? SplitFaces(ReadOnlySpan<BrepFaceId> faces,
        ReadOnlySpan<(ISurface3d Surface, Bounds2d Domain)> tools, CancellationToken cancellationToken = default) =>
        SplitFacesCore(faces, tools, out _, cancellationToken);

    private (Brep Body, ImmutableArray<int> AdditionalFaces)? SplitFacesCore(ReadOnlySpan<BrepFaceId> faces,
        ReadOnlySpan<(ISurface3d Surface, Bounds2d Domain)> tools, out List<BrepFaceId>[] groups, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (faces.IsEmpty || faces.Length > 100_000)
            throw new ArgumentException("Select between one and 100,000 faces.", nameof(faces));
        if (tools.IsEmpty || tools.Length > 4096)
            throw new ArgumentException("Supply between one and 4096 tools.", nameof(tools));
        groups = new List<BrepFaceId>[faces.Length];
        var unique = new HashSet<BrepFaceId>();
        for (var i = 0; i < faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = faces[i];
            if ((uint)id.Index >= (uint)_faces.Length)
                throw new ArgumentOutOfRangeException(nameof(faces));
            if (!unique.Add(id))
                throw new ArgumentException("Each selected face must be distinct.", nameof(faces));
            groups[i] = [id];
        }

        var body = this;
        var tolerance = Tolerance > 0 ? Tolerance : DefaultTolerance;
        var interior = faces.Length == 1 && tools.Length == 4 && IsOrientedSheet &&
            _faces is [{ Loops.Length: 1, SurfaceLabel: null, ProceduralBlend: null, ProceduralSweep: null,
                DraftedSurface: null, OffsetDefinition: null }]
            ? new List<BrepFaceSurfaceSection>(4) : null;
        var expectedInteriorCount = 0;
        foreach (var (surface, domain) in tools)
        {
            cancellationToken.ThrowIfCancellationRequested();
            expectedInteriorCount++;
            var tool = CreateSplitTool(surface, domain);
            var toolFace = tool._faces[0];
            var graph = new ProtoTopologyManager(tolerance, tolerance);
            var edges = new List<ProtoEdgeId>();
            var closed = new List<(List<BrepFaceId> Group, BrepFaceSurfaceSection Section)>();
            foreach (var group in groups)
                foreach (var id in group)
                {
                    var face = body.GetFace(id);
                    var hit = toolFace.Plane is { } plane
                        ? body.IntersectFaceSurface(id, plane, toolFace.Surface.ActiveSurfaceBounds, tolerance, cancellationToken)
                        : body.IntersectFaceSurface(id, toolFace.Surface, toolFace.Surface.ActiveSurfaceBounds, tolerance, cancellationToken);
                    foreach (var section in hit.Sections)
                    {
                        cancellationToken.ThrowIfCancellationRequested();
                        if (section.Kind != SplineSectionKind.Crossing)
                            continue;
                        var source = new CurveOnSurface(face.Surface, section.FaceParameters);
                        var range = new ParameterInterval(source.DomainStart, source.DomainEnd);
                        if (body.ClassifyFaceUv(id, source.EvaluateUv(range.Midpoint), tolerance).Location != BrepFacePointLocation.Interior)
                            continue;
                        var start = body.ClassifyFaceUv(id, source.EvaluateUv(range.Min), tolerance);
                        var end = body.ClassifyFaceUv(id, source.EvaluateUv(range.Max, SplineKnotSide.Left), tolerance);
                        if (start.Location == BrepFacePointLocation.Interior || end.Location == BrepFacePointLocation.Interior)
                        {
                            var first = source.EvaluateUv(range.Min);
                            var last = source.EvaluateUv(range.Max, SplineKnotSide.Left);
                            var resolution = FaceUvRegion.ReadResolution(face.Surface.ActiveSurfaceBounds);
                            if (start.Location == end.Location && double.Hypot(first.X - last.X, first.Y - last.Y) <= 8 * resolution &&
                                section.Curve.Evaluate(range.Min).OffsetFrom(section.Curve.Evaluate(range.Max, SplineKnotSide.Left)).Length <= tolerance)
                                closed.Add((group, section));
                            else if (toolFace.Plane is not null && start.Location == BrepFacePointLocation.Interior &&
                                end.Location == BrepFacePointLocation.Interior)
                                interior?.Add(section);
                            continue;
                        }
                        var related = graph.RelateFaceIntersection(section.Curve, new(body, id, source),
                            new(tool, new(0), new(toolFace.Surface, section.ToolParameters)), tolerance, cancellationToken: cancellationToken);
                        edges.AddRange(related.Edges.ToArray());
                    }
                }
            if (interior?.Count != expectedInteriorCount || edges.Count > 0 || closed.Count > 0)
                interior = null;
            if (edges.Count > 0)
            {
                var imprinted = graph.ImprintFaceSections(body, edges.ToArray(), cancellationToken);
                foreach (var group in groups)
                    for (var i = group.Count - 1; i >= 0; i--)
                        if (imprinted.FaceDescendants.TryGetValue(group[i], out var pieces))
                            for (var j = 1; j < pieces.Length; j++)
                                group.Add(pieces[j]);
                body = imprinted.Body.WithMeasuredSplitEndpointZones(imprinted, body._vertices.Length, tolerance, cancellationToken);
            }

            foreach (var (group, section) in closed)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var trim = section.FaceParameters;
                var range = new ParameterInterval(trim.DomainStart, trim.DomainEnd);
                var sample = trim.Evaluate(range.Midpoint);
                var candidates = group.Where(id => body.ClassifyFaceUv(id, new(sample.X, sample.Y), tolerance).Location ==
                    BrepFacePointLocation.Interior).ToArray();
                if (candidates.Length != 1)
                    throw new InvalidOperationException("A closed section does not lie within a unique face fragment.");
                // The tool's periodic chart can give the two ends different trim sectors. The target has one interior seam vertex.
                var face = candidates[0];
                var point = section.Curve.Evaluate(range.Min);
                var vertex = new BrepVertexId(body._vertices.Length);
                var prepared = body.WithFaceVertexLoops([(face, new(point))], cancellationToken);
                var cut = prepared.InsertFaceSection(face, new(section.Curve, range, vertex, vertex) { Tolerance = tolerance },
                    trim, tolerance, cancellationToken);
                if (cut.NewFace is not { } newFace)
                    throw new InvalidOperationException("A closed interior section did not divide its face.");
                group.Add(newFace);
                body = cut.Body;
            }
        }

        var additional = groups.Select(group => group.Count - 1).ToImmutableArray();
        if (interior is { Count: 4 } && TrySplitClosedInteriorStripLoop(faces[0], interior, tolerance, cancellationToken) is { } split)
            return (split, [1]);
        return additional.Any(count => count > 0) ? (body, additional) : null;
    }

    private Brep WithMeasuredSplitEndpointZones(ProtoFaceSectionImprint imprint, int firstNewVertex,
        double tolerance, CancellationToken cancellationToken)
    {
        if (_vertices.Length <= firstNewVertex || !imprint.FaceDescendants.Values.Any(faces => faces.Length > 1))
            return this;

        var sectionEndpoints = new HashSet<BrepVertexId>();
        foreach (var id in imprint.Edges.Values)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = GetEdge(id);
            if (edge.StartVertex is { } first && first.Index >= firstNewVertex)
                sectionEndpoints.Add(first);
            if (edge.EndVertex is { } last && last.Index >= firstNewVertex)
                sectionEndpoints.Add(last);
        }

        var gaps = new Dictionary<BrepVertexId, (double Limit, double Upper)>();
        foreach (var id in imprint.Vertices.Values)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!sectionEndpoints.Contains(id))
                continue;
            var vertex = GetVertex(id);
            var roundoff = Math.Min(tolerance / 2, CertifiedGeometry.Gamma(64) * vertex.Point.MaximumMagnitude);
            // A zero stored zone already uses the body tolerance in Full validation.
            if (vertex.Tolerance > 0 && vertex.Tolerance / 2 < roundoff)
                gaps.TryAdd(id, (roundoff, 0));
        }
        if (gaps.Count == 0)
            return this;

        for (var i = 0; i < _faces.Length; i++)
        {
            var face = _faces[i];
            for (var j = 0; j < face.Loops.Length; j++)
            {
                var loop = GetLoop(face.Loops[j]);
                if (loop.Vertex is { } collapsed)
                    gaps.Remove(collapsed);
                for (var k = 0; k < loop.TrimCount; k++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var trim = loop.GetTrim(k);
                    // Edge endpoint measurements cannot certify a whole singular trim on the support.
                    if (trim.SingularVertex is { } singular)
                        gaps.Remove(singular);
                    if (trim.Edge is not { } edgeId)
                        continue;
                    var edge = GetEdge(edgeId);
                    var use = new BrepEdgeUseReference(new(i), j, k, trim.IsReversed);
                    Include(edge.StartVertex, trim.IsReversed, use, face, trim);
                    Include(edge.EndVertex, !trim.IsReversed, use, face, trim);
                }
            }
        }

        BrepVertex[]? vertices = null;
        foreach (var (id, (limit, upper)) in gaps)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var vertex = GetVertex(id);
            if (!(upper > vertex.Tolerance / 2 && upper <= limit))
                continue;
            // The accepted gap is half the stored vertex zone.
            var diameter = Math.BitIncrement(2 * upper);
            if (!(diameter <= tolerance))
                continue;
            vertices ??= (BrepVertex[])_vertices.Clone();
            vertices[id.Index] = vertex with { Tolerance = diameter };
        }
        return vertices is null
            ? this
            : new(vertices, _edges, _loops, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);

        void Include(BrepVertexId? endpoint, bool atEnd, BrepEdgeUseReference use, BrepFace face, BrepTrim trim)
        {
            if (endpoint is not { } id || !gaps.TryGetValue(id, out var gap) || gap.Upper > gap.Limit)
                return;
            var upper = ReadUpper(id, atEnd, use, face, trim);
            gaps[id] = (gap.Limit, Math.Max(gap.Upper, upper));
        }

        double ReadUpper(BrepVertexId id, bool atEnd, BrepEdgeUseReference use, BrepFace face, BrepTrim trim)
        {
            try
            {
                // A procedural face requires endpoint witnesses on its exact definition.
                if (face.ProceduralBlend is not null || face.ProceduralSweep is not null || trim.ParameterCurve is null ||
                    GetEdgeUseVertexGap(use, atEnd) is not { FaceFoot: { } foot } sample || sample.Vertex != id ||
                    !CurveGapQueries.TryBoundPointDistance(sample.VertexPoint, sample.EdgePoint, out var spatial) ||
                    !CurveGapQueries.TryBoundPointDistance(sample.VertexPoint, foot.Point, out var projected))
                    return double.PositiveInfinity;

                // Both the trim lift and the support projection must fit the new endpoint zone.
                var uv = EvaluateParameterTrim(trim, atEnd ? 1 : 0);
                var lift = face.Plane?.Evaluate(uv.X, uv.Y) ?? face.Surface.Evaluate(uv.X, uv.Y);
                if (!CurveGapQueries.TryBoundPointDistance(sample.VertexPoint, lift, out var lifted))
                    return double.PositiveInfinity;

                var upper = Math.Max(Math.Max(spatial, sample.EdgeDistance), Math.Max(projected, foot.Distance));
                return Math.Max(upper, lifted);
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
            {
                return double.PositiveInfinity;
            }
        }
    }

    private static Brep CreateSplitTool(ISurface3d surface, Bounds2d domain)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (!domain.IsBounded || !(domain.Width > 0 && double.IsFinite(domain.Width) && domain.Height > 0 && double.IsFinite(domain.Height)))
            throw new ArgumentOutOfRangeException(nameof(domain));
        if (surface is PlanarSurface3d plane)
            return BrepPrimitives.CreatePlanarRectangle(plane, domain);
        if (surface is BSplineSurface spline)
        {
            spline.ValidateActiveDomain(domain, nameof(domain));
            return BrepPrimitives.CreateRectangularSplineSheet(spline.Extract(domain), null);
        }
        if (surface is CylinderSurface3d cylinder && domain.Width <= Math.Tau)
        {
            var start = cylinder.Evaluate(0, domain.Min.Y);
            var end = cylinder.Evaluate(0, domain.Max.Y);
            var generator = new LineSegment3d(start, end).ToBSplineCurve().Reparameterize(domain.V);
            var degrees = new ParameterInterval(domain.Min.X * (180 / Math.PI), domain.Max.X * (180 / Math.PI));
            return BrepPrimitives.CreateRectangularSplineSheet(BSplineSurface.CreateRevolutionSector(generator, cylinder.Frame, degrees), null);
        }
        throw new NotSupportedException("A split tool requires a bounded plane, spline, or cylinder of at most one turn.");
    }
}
