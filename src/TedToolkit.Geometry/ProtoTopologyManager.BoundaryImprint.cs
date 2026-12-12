// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts on-edge and on-vertex imprints from topology/proto_topology/p2.rs and topology/brep/p9.rs.

namespace TedToolkit.Geometry;

internal readonly record struct ProtoVertexContactId(ProtoVertexId Vertex, int Definition, bool IsSecond);

internal sealed record ProtoVertexImprint(Brep Body, IReadOnlyDictionary<ProtoVertexContactId, BrepVertexId> Vertices,
    IReadOnlyDictionary<BrepEdgeId, BrepEdgeId[]> EdgePieces);

internal sealed partial class ProtoTopologyManager
{
    // Materialize contacts attached to the original body's edges or vertices before inserting section edges.
    internal ProtoVertexImprint ImprintBoundaryVertices(Brep body, CancellationToken cancellationToken = default) =>
        ImprintVertices(body, includeFaceInteriors: false, cancellationToken);

    internal ProtoVertexImprint ImprintBoundaryAndFaceVertices(Brep body, CancellationToken cancellationToken,
        bool resolveLinearDefinitions = false) =>
        ImprintVertices(body, includeFaceInteriors: true, cancellationToken, preserveMatchedTrimParameters: true,
            resolveLinearDefinitions: resolveLinearDefinitions);

    private ProtoVertexImprint ImprintVertices(Brep body, bool includeFaceInteriors, CancellationToken cancellationToken,
        bool preserveMatchedTrimParameters = false, bool resolveLinearDefinitions = false)
    {
        ArgumentNullException.ThrowIfNull(body);
        cancellationToken.ThrowIfCancellationRequested();
        var positions = new Dictionary<ProtoVertexContactId, BrepVertexId>();
        var contacts = new Dictionary<BrepEdgeId, List<BoundaryImprintContact>>();
        var onFaces = new List<(ProtoVertexContactId Key, BrepFaceId Face, Point2d Parameters, Point3d Position, double Tolerance)>();
        var reused = new Dictionary<ProtoVertexContactId, ProtoVertexContactId>();
        foreach (var vertex in VertexIds)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var definitions = GetDefinitions(vertex);
            var retained = resolveLinearDefinitions ? ResolveLinearVertexDefinitions(definitions) : null;
            for (var i = 0; i < definitions.Length; i++)
            {
                if (retained is not null && retained[i] != i)
                {
                    reused.Add(new(vertex, i, false), new(vertex, retained[i], false));
                    reused.Add(new(vertex, i, true), new(vertex, retained[i], true));
                    continue;
                }
                var definition = definitions[i];
                ReadContact(new(vertex, i, false), definition.First, definition.Position, definition.Tolerance);
                ReadContact(new(vertex, i, true), definition.Second, definition.Position, definition.Tolerance);
            }
        }

        var vertices = new List<BrepVertex>(body.Vertices.ToArray());
        var cuts = new Dictionary<BrepEdgeId, List<(double Parameter, BrepVertexId Vertex)>>();
        foreach (var (edgeId, onEdge) in contacts.OrderBy(entry => entry.Key.Index))
        {
            var edge = body.GetEdge(edgeId);
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end)
                throw new InvalidOperationException("An imprinted edge needs both topological endpoints.");
            var previous = edge.Interval.Min;
            var sites = new List<(double Parameter, BrepVertexId Vertex)>();
            foreach (var contact in onEdge.OrderBy(item => item.Parameter))
            {
                cancellationToken.ThrowIfCancellationRequested();
                var parameter = contact.Parameter;
                var resolution = 1.2e-8 * (1 + Math.Abs(parameter));
                if (!(double.IsFinite(parameter) && edge.Interval.Min - resolution <= parameter &&
                    parameter <= edge.Interval.Max + resolution))
                    throw new ArithmeticException("A classified contact is outside its original edge interval.");

                if (parameter <= previous + resolution ||
                    parameter < edge.Interval.Max - resolution && IsShort(edge.Curve, previous, parameter, vertices[start.Index].Tolerance))
                {
                    positions.Add(contact.Key, start);
                    continue;
                }
                if (parameter >= edge.Interval.Max - resolution ||
                    IsShort(edge.Curve, parameter, edge.Interval.Max, vertices[end.Index].Tolerance))
                {
                    positions.Add(contact.Key, end);
                    continue;
                }

                var point = edge.Curve.Evaluate(parameter, SplineKnotSide.Right);
                var left = edge.Curve.Evaluate(parameter, SplineKnotSide.Left);
                var gap = Math.Max(point.OffsetFrom(left).Length, point.OffsetFrom(contact.Position).Length);
                if (!(gap <= Math.Max(edge.Tolerance, contact.Tolerance)))
                    throw new ArithmeticException("The classified contact cannot be placed on both sides of the edge split.");
                start = new(vertices.Count);
                vertices.Add(new(point) { Tolerance = Math.Max(edge.Tolerance, gap) });
                sites.Add((parameter, start));
                positions.Add(contact.Key, start);
                previous = parameter;
            }
            if (sites.Count > 0)
                cuts.Add(edgeId, sites);
        }

        cancellationToken.ThrowIfCancellationRequested();
        var applied = body.ApplyBoundarySplits(vertices.ToArray(), cuts, cancellationToken, preserveMatchedTrimParameters,
            cleanPoleTrimEnds: includeFaceInteriors && KeepDistinctBooleanRims);
        var edited = applied.Body;
        var faceVertices = new List<(BrepFaceId Face, BrepVertex Vertex)>();
        var placed = new Dictionary<(ProtoVertexId Vertex, BrepFaceId Face, Point3d Position), BrepVertexId>();
        foreach (var contact in onFaces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var location = edited.ClassifyFaceUv(contact.Face, contact.Parameters, contact.Tolerance);
            if (location.Location == BrepFacePointLocation.Edge)
            {
                // A section can enter the open UV region while still inside an edge's distance tube.
                // Keep its authored face station when the chart resolves it as interior.
                var chartLocation = edited.ClassifyFaceUv(contact.Face, contact.Parameters, tolerance: 0);
                if (chartLocation.Location == BrepFacePointLocation.Interior)
                    location = chartLocation;
            }
            if (location.Vertex is { } existing)
            {
                positions.Add(contact.Key, existing);
                continue;
            }
            if (location.Location != BrepFacePointLocation.Interior)
                throw new InvalidOperationException("A face contact no longer lies in the interior of its classified face.");
            var point = edited.GetFace(contact.Face).Surface.Evaluate(contact.Parameters.X, contact.Parameters.Y);
            var gap = point.OffsetFrom(contact.Position).Length;
            if (!(gap <= contact.Tolerance))
                throw new ArithmeticException("The face contact is outside the modeled placement tolerance.");
            var site = (contact.Key.Vertex, contact.Face, point);
            if (placed.TryGetValue(site, out var shared))
            {
                positions.Add(contact.Key, shared);
                continue;
            }
            var vertex = new BrepVertexId(edited.Vertices.Length + faceVertices.Count);
            var model = new BrepVertex(point) { Tolerance = gap };
            faceVertices.Add((contact.Face, model));
            positions.Add(contact.Key, vertex);
            placed.Add(site, vertex);
        }
        foreach (var (discarded, kept) in reused)
            if (positions.TryGetValue(kept, out var final))
                positions.Add(discarded, final);
        return new(edited.WithFaceVertexLoops(faceVertices, cancellationToken), positions, applied.EdgePieces);

        void ReadContact(ProtoVertexContactId key, ProtoBoundaryContact? source, Point3d position, double tolerance)
        {
            if (source is not { } contact || !ReferenceEquals(body, contact.Body))
                return;
            if (contact.Witness.Vertex is { } vertex)
                positions.Add(key, vertex);
            else if (contact.Witness.Edge is { } edge && contact.Witness.EdgeParameter is { } parameter)
            {
                if (!contacts.TryGetValue(edge, out var list))
                    contacts.Add(edge, list = []);
                list.Add(new(key, parameter, position, tolerance));
            }
            else if (includeFaceInteriors && contact.IsOnFace && contact.Witness.Face is { } face)
            {
                var uv = contact.Witness.SurfaceParameters ?? throw new InvalidOperationException("A face contact requires UV coordinates.");
                onFaces.Add((key, face, uv, position, tolerance));
            }
        }

        static bool IsShort(ICurve3d curve, double start, double end, double tolerance) =>
            tolerance > 0 && curve.ApproximateLength(2, new(start, end)) < tolerance &&
            curve.ApproximateLength(10, new(start, end)) < tolerance;
    }

    private readonly record struct BoundaryImprintContact(ProtoVertexContactId Key, double Parameter, Point3d Position, double Tolerance);
}
