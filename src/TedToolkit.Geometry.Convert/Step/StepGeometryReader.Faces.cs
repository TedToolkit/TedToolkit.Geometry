// Adapts planar face bounds and their orientations in SolidCore's solidcore-step/src/topology.rs. See NOTICE.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private const int MaxFaceBounds = 10_000;
    private const int MaxFaceOccurrences = 100_000;

    /// <summary>Reads a STEP face on an explicit or inferred plane as a single-face B-rep sheet.</summary>
    /// <param name="id">An ADVANCED_FACE, FACE_SURFACE or FACE instance ID.</param>
    /// <returns>The plane, shared edges, and exact UV loops in a validated B-rep record.</returns>
    /// <remarks>
    /// Edge loops and polygon loops are accepted. A FACE without a support must have coplanar boundaries.
    /// A nearly planar cone is accepted when its apex and sampled boundary are within the distance uncertainty
    /// of the plane through the cone's placement origin perpendicular to its axis.
    /// </remarks>
    /// <exception cref="StepGeometryException">A reference, oriented boundary, or geometric support is invalid.</exception>
    /// <exception cref="NotSupportedException">The surface, edge, or boundary kind is outside planar face support.</exception>
    /// <exception cref="ArithmeticException">The geometry cannot be represented at double precision.</exception>
    public BrepRecord ReadPlanarFace(ulong id)
    {
        var face = ReadSupportedFace(id, allowImplicit: true);
        var topology = new StepFaceTopology(this);
        var loops = new List<LoopRecord>();
        var implicitPlane = face.Name == "FACE";
        var reversed = !implicitPlane && !ReadBoolean(face, 3);
        var bounds = ReadFaceBounds(face, reversed, topology, allowBoundlessRingTorus: false);
        PlanarSurface3d? authoredPlane = null;
        if (!implicitPlane)
        {
            var supportId = ReferenceAt(face, 2, "face support");
            var tolerance = Math.Min(DistanceToleranceMillimeters, SurfaceParameterCurves.MaximumTolerance);
            var (surface, flips) = CanonicalFaceSupport(supportId, ReadSurface(supportId), bounds, topology, tolerance);
            authoredPlane = surface as PlanarSurface3d ??
                throw new NotSupportedException($"STEP instance #{id} requires a nonplanar face evaluator.");
            reversed ^= flips;
            if (flips)
                bounds = ReverseFaceBounds(bounds);
        }
        topology.ApplyVertexJoins([bounds]);
        MergeTwinEdges(topology, [bounds]);
        DropInnerSlits(topology, [bounds]);
        var plane = authoredPlane ?? InferFacePlane(id, bounds, topology);
        var record = RepairFaceLoops(AppendPlanarFace(id, plane, bounds, reversed, topology, loops, implicitPlane),
            loops, bounds.HasOuterEdge, topology, id);
        return topology.Build(id, [.. loops], [record]);
    }

    private StepFaceBounds ReadFaceBounds(StepEntity face, bool faceReversed, StepFaceTopology topology,
        bool allowBoundlessRingTorus = true)
    {
        var ids = ReadList(face.Id, face.Parameters.ElementAtOrDefault(1), "face bounds");
        if (ids.IsEmpty && allowBoundlessRingTorus && HasAuthoredRingTorusSupport(face))
            return new([], [], false, IsBoundlessRingTorus: true);
        if (ids.IsEmpty || ids.Length > MaxFaceBounds)
            throw new StepGeometryException(face.Id, "The face has an unsupported number of bounds.");
        var orderedBounds = new List<(StepEntity Bound, int AuthoredIndex)>(ids.Length);
        var hasOuter = false;
        for (var i = 0; i < ids.Length; i++)
        {
            var bound = RequireEntity(Reference(face.Id, ids[i], "face bound"));
            var outer = bound.Name == "FACE_OUTER_BOUND";
            if (!outer && bound.Name != "FACE_BOUND")
                throw new StepGeometryException(bound.Id, "Expected a face bound.");
            if (outer && hasOuter)
                throw new StepGeometryException(bound.Id, "The face declares more than one outer bound.");
            if (outer)
            {
                orderedBounds.Insert(0, (bound, i));
                hasOuter = true;
            }
            else
                orderedBounds.Add((bound, i));
        }
        var boundaries = new List<FaceBoundaryUse[]>(ids.Length);
        var vertices = new List<StepVertex>();
        var hasOuterEdge = false;
        var allAuthoredBoundsArePolygons = true;
        var remaining = MaxFaceOccurrences;
        var firstAuthoredEdgeIndex = ids.Length;
        FaceBoundaryUse[]? firstAuthoredPolygon = null;
        foreach (var (bound, authoredIndex) in orderedBounds)
        {
            var loop = RequireEntity(ReferenceAt(bound, 1, "face bound loop"));
            allAuthoredBoundsArePolygons &= loop.Name == "POLY_LOOP";
            var reversed = !ReadBoolean(bound, 2) ^ faceReversed;
            if (loop.Name == "VERTEX_LOOP")
            {
                vertices.Add(ReadEdgeVertex(ReferenceAt(loop, 1, "vertex loop vertex")));
                continue;
            }
            var uses = loop.Name switch
            {
                "EDGE_LOOP" => ReadEdgeLoop(loop, reversed, topology, remaining),
                "POLY_LOOP" => ReadPolyLoop(loop, reversed, topology, remaining),
                _ => throw new NotSupportedException($"STEP instance #{loop.Id} is not an edge, polygon, or vertex loop."),
            };
            remaining -= uses.Length;
            boundaries.Add(uses);
            hasOuterEdge |= bound.Name == "FACE_OUTER_BOUND";
            if (authoredIndex < firstAuthoredEdgeIndex)
            {
                firstAuthoredEdgeIndex = authoredIndex;
                firstAuthoredPolygon = loop.Name == "POLY_LOOP" ? uses : null;
            }
        }
        var inferredPolygon = face.Name == "FACE" && firstAuthoredPolygon is not null
            ? ReadImplicitPolygonPlane(face.Id, firstAuthoredPolygon, topology, preserveChart: allAuthoredBoundsArePolygons)
            : null;
        var straightEdgeCount = face.Name == "FACE" && ids.Length == 1 && firstAuthoredPolygon is null && boundaries.Count == 1
            ? boundaries[0].Length
            : 0;
        return new(boundaries, vertices, hasOuterEdge, InferredPolygonPlane: inferredPolygon, StraightEdgeClockCount: straightEdgeCount);
    }

    private bool HasAuthoredRingTorusSupport(StepEntity face)
    {
        if (face.Name == "FACE")
            return false;
        var support = RequireEntity(ReferenceAt(face, 2, "face support"));
        // Check the authored radii before a bounded signed torus could be mapped to a positive chart.
        return support is { Name: "TOROIDAL_SURFACE", Records.Length: 1 } &&
            ReadData(() => _geometryRecords.ReadAnalyticSurface(support.Id)) is
                StepAnalyticSurfaceRecord.Torus { MinorRadius: > 0 } torus && torus.MajorRadius > torus.MinorRadius;
    }

    private FaceBoundaryUse[] ReadEdgeLoop(StepEntity loop, bool reversed, StepFaceTopology topology, int remaining)
    {
        var members = ReadList(loop.Id, loop.Parameters.ElementAtOrDefault(1), "edge loop members");
        if (members.IsEmpty || members.Length > remaining)
            throw new StepGeometryException(loop.Id, "The face has an empty or oversized edge loop.");
        var edges = new StepEdgeUse[members.Length];
        for (var i = 0; i < edges.Length; i++)
            edges[i] = ReadEdgeUse(Reference(loop.Id, members[i], "edge loop member"));

        // Join in the authored traversal so reversing a face use keeps the same representative vertex.
        var indexed = new FaceBoundaryUse[edges.Length];
        for (var i = 0; i < edges.Length; i++)
        {
            var use = edges[i];
            var index = reversed ? edges.Length - 1 - i : i;
            indexed[index] = new(topology.IndexEdge(use.Edge), use.IsReversed ^ reversed, use.Edge.Id);
        }
        for (var i = 0; i < edges.Length; i++)
            if (!topology.MeetVertices(edges[i].End, edges[(i + 1) % edges.Length].Start))
                throw new StepGeometryException(loop.Id, "Successive uses must share a STEP vertex or meet within their tolerances.");
        return indexed;
    }

    private FaceRecord AppendPlanarFace(ulong id, PlanarSurface3d plane, StepFaceBounds bounds,
        bool faceReversed, StepFaceTopology topology, List<LoopRecord> loops, bool implicitPlane, StepImportTrace? trace = null)
    {
        var uses = ToParameterUses(bounds.Edges);
        var tolerance = Math.Clamp(DistanceToleranceMillimeters, 1e-7, SurfaceParameterCurves.MaximumTolerance);
        var spatial = SpatialFaceUses(uses, topology);
        var outer = 0;
        if (!bounds.HasOuterEdge && !implicitPlane && spatial.Length > 1)
        {
            outer = FindLargestPlanarLoop(spatial);
            (spatial[0], spatial[outer]) = (spatial[outer], spatial[0]);
        }
        if (!SurfaceBoundaryExtent.TryMeasure(plane, spatial, tolerance, out var domain))
        {
            if (trace is not null)
                trace.FaceWithoutPlanarArea = id;
            throw new StepGeometryException(id, "The planar boundary does not enclose a two-dimensional extent.");
        }
        var projected = implicitPlane ? null :
            MeasurePlanarSplineGaps(id, plane, bounds.Edges, uses, topology, tolerance);
        if (outer != 0)
            (uses[0], uses[outer]) = (uses[outer], uses[0]);

        var loopIndices = ImmutableArray.CreateBuilder<int>(uses.Length + bounds.Vertices.Count);
        for (var i = 0; i < uses.Length; i++)
        {
            if (!BrepConverter.TryRecoverExactParameterLoop(plane, topology.Edges, uses[i], out var loop, tolerance, domain))
                throw new StepGeometryException(id, "A boundary cannot be lifted from the planar chart within tolerance.");
            loopIndices.Add(loops.Count);
            loops.Add(loop);
        }
        AppendVertexLoops(plane, bounds.Vertices, tolerance, topology, loops, loopIndices);
        var face = FaceRecord.FromPlane(SurfaceConverter.WritePlane(plane), new(domain.Min.X, domain.Min.Y, domain.Max.X, domain.Max.Y),
            loopIndices.MoveToImmutable(), firstSideIsReversed: faceReversed);
        topology.CoverPlanarSplineGaps(uses);
        if (projected is not null)
            topology.CoverProjectedSplineLifts(id, plane, face, loops, projected, tolerance);
        return face;
    }

    private StepEntity ReadSupportedFace(ulong id, bool allowImplicit = false)
    {
        var face = RequireEntity(id);
        if (face.Records.Length != 1 || (face.Name is not ("ADVANCED_FACE" or "FACE_SURFACE") && !(allowImplicit && face.Name == "FACE")))
            throw new NotSupportedException($"STEP instance #{id} has no supported face representation.");
        return face;
    }

    private static ParameterLoopUse[][] ToParameterUses(IReadOnlyList<FaceBoundaryUse[]> boundaries) =>
        boundaries.Select(boundary => boundary.Select(use =>
            new ParameterLoopUse(use.Edge, use.IsReversed)).ToArray()).ToArray();

    private static StepFaceBounds ReverseFaceBounds(StepFaceBounds bounds) =>
        bounds with { Edges = bounds.Edges.Select(loop => ReverseBoundaryUses(loop).ToArray()).ToList() };

    private static IReadOnlyList<SurfaceBoundaryEdge>[] SpatialFaceUses(ParameterLoopUse[][] uses, StepFaceTopology topology) =>
        uses.Select(boundary => (IReadOnlyList<SurfaceBoundaryEdge>)boundary.Select(use =>
            topology.Modeled[use.Edge] with { IsReversed = use.IsReversed }).ToArray()).ToArray();

    private readonly record struct FaceBoundaryUse(int Edge, bool IsReversed, ulong? SourceEdge = null,
        ParameterInterval? UnsplitInterval = null);
    private sealed record StepFaceBounds(List<FaceBoundaryUse[]> Edges, List<StepVertex> Vertices, bool HasOuterEdge,
        bool IsBoundlessRingTorus = false, PlanarSurface3d? InferredPolygonPlane = null, int StraightEdgeClockCount = 0);

    private sealed partial class StepFaceTopology(StepGeometryReader reader)
    {
        private readonly List<VertexRecord> _vertices = [];
        private readonly HashSet<int> _offSurfaceEdges = [];
        private readonly Dictionary<ulong, int> _vertexIndices = [];
        private readonly Dictionary<ulong, int> _edgeIndices = [];
        private readonly Dictionary<(ulong First, ulong Last), int> _polygonEdges = [];
        internal List<EdgeRecord> Edges { get; } = [];
        internal List<SurfaceBoundaryEdge> Modeled { get; } = [];
        internal int ContinuedPatchCount { get; set; }
        internal VertexRecord Vertex(int index) => _vertices[index];

        internal BrepRecord Build(ulong id, ImmutableArray<LoopRecord> loops, ImmutableArray<FaceRecord> faces)
        {
            var faceUses = faces.Select((face, index) => new FaceUseRecord(index, face.FirstSideIsReversed)).ToImmutableArray();
            return Build(id, loops, faces, [new(faceUses, [])], [new(true, false, [new(0, false)])]);
        }

        internal BrepRecord Build(ulong id, ImmutableArray<LoopRecord> loops, ImmutableArray<FaceRecord> faces,
            ImmutableArray<ShellRecord> shells, ImmutableArray<RegionRecord> regions, StepImportTrace? trace = null)
        {
            // Assembly::add_vertex and add_edge start each entity at the working STEP
            // tolerance. Publish that allowance together with the measured raises.
            var tolerance = Math.Clamp(reader.DistanceToleranceMillimeters, MinimumImportTolerance, MaximumImportTolerance);
            var vertices = _vertices.Select(vertex => vertex.Tolerance < tolerance
                ? vertex with { Tolerance = tolerance } : vertex).ToImmutableArray();
            var edges = Edges.Select(edge => edge.Tolerance < tolerance
                ? edge with { Tolerance = tolerance } : edge).ToImmutableArray();
            var record = new BrepRecord(BrepRecord.CurrentVersion, vertices, edges, loops, faces, shells, regions)
                { Tolerance = tolerance };
            try
            {
                record.ValidateTopology(requireMatchingTrimParameters: true);
                if (trace is not null)
                    trace.ContinuedPatchCount = ContinuedPatchCount;
                if (trace is not null && _offSurfaceEdges.Count > 0)
                {
                    trace.OffSurfaceEdgeCount = _offSurfaceEdges.Count;
                    trace.LargestEdgeAllowance = _offSurfaceEdges.Max(index => edges[index].Tolerance);
                }
                return record;
            }
            catch (ArgumentException exception)
            {
                throw new StepGeometryException(id, "The faces, shells and regions do not form a valid B-rep.", exception);
            }
        }

        internal int IndexVertex(StepVertex vertex)
        {
            if (_vertexIndices.TryGetValue(vertex.Id, out var index))
                return index;
            index = _vertices.Count;
            _vertexIndices.Add(vertex.Id, index);
            _vertices.Add(new(Write(vertex.Point), null));
            return index;
        }

        internal int IndexPoleVertex(StepVertex? authored, Point3d point, double tolerance)
        {
            if (authored is not { } vertex)
                return AddVertex(point);
            var index = IndexVertex(vertex);
            SetVertexReach(index, point, tolerance);
            return index;
        }

        internal int AddVertex(Point3d point)
        {
            _vertices.Add(new(Write(point), null));
            return _vertices.Count - 1;
        }

        internal void SetVertexReach(int index, Point3d point, double tolerance)
        {
            var vertex = _vertices[index];
            var gap = Read(vertex.Point).OffsetFrom(point).Length;
            if (gap > vertex.Tolerance)
                _vertices[index] = vertex with { Tolerance = Math.Max(tolerance, gap) };
        }

        internal bool TryCoverVertexLoopGap(int index, double distance)
        {
            var margin = VertexGapMargin * distance;
            if (!(margin <= MaximumVertexReach))
                return false;
            // solidcore-step/src/assembly.rs::vertex_cover uses the original stated tolerance after a finer read.
            var stated = reader.FinerReadStatedTolerance;
            if (stated == 0)
                stated = ImportContext(reader.Context).DistanceUncertaintyMillimeters!.Value;
            var required = Math.Max(margin, Math.Min(4 * margin, stated));
            var vertex = _vertices[index];
            _vertices[index] = vertex with { Tolerance = Math.Max(vertex.Tolerance, required) };
            return true;
        }

        internal bool BoundaryContainsVertex(FaceBoundaryUse[] uses, StepVertex vertex) =>
            _vertexIndices.TryGetValue(vertex.Id, out var index) &&
            uses.Any(use => Edges[use.Edge].StartVertex == index || Edges[use.Edge].EndVertex == index);

        internal int AddSeam(BSplineCurve curve, int start, int end, CircleRecord? circleLabel = null)
        {
            var index = Edges.Count;
            AddEdge(new(BrepConverter.WriteCurve(curve), curve.DomainStart, curve.DomainEnd, start, end, false, null)
            {
                CurveLabel = circleLabel,
            });
            return index;
        }

        internal int IndexEdge(StepEdgeCurve edge)
        {
            if (_edgeIndices.TryGetValue(edge.Id, out var index))
                return index;
            index = Edges.Count;
            _edgeIndices.Add(edge.Id, index);
            var first = IndexVertex(edge.Start);
            var last = IndexVertex(edge.End);
            var reach = ReadEndpointReaches(edge);
            ApplyMeasuredEndpoint(first, reach.Start);
            ApplyMeasuredEndpoint(last, reach.End);
            if (first != last && edge.Start.Point == edge.End.Point)
                MeetVertices(edge.Start, edge.End);
            ICurve3d geometry = edge.CircularForm is { } circular ? circular.Circle : edge.Curve;
            var interval = edge.CircularForm?.Angles ?? edge.Interval;
            var definition = new EdgeRecord(BrepConverter.WriteCurve(geometry), interval.Min, interval.Max,
                first, last, false, null);
            if (geometry is Circle3d or Ellipse3d)
                definition = BrepConverter.WithAnalyticEdgeForm(definition);
            AddEdge(definition);
            return index;

            // Assembly::raise_vertex widens the initialized working tolerance only when needed.
            // For a projected LINE endpoint the measured reach already includes the gap margin.
            void ApplyMeasuredEndpoint(int vertex, StepEndpointReach endpoint)
            {
                var stated = reader.FinerReadStatedTolerance;
                if (endpoint.IsLineRoundoff && stated == 0)
                    stated = ImportContext(reader.Context).DistanceUncertaintyMillimeters!.Value;
                var covered = Math.Max(endpoint.Distance, Math.Min(stated, 4 * endpoint.Distance));
                RaiseEndpointReach(vertex, covered);
            }
        }

        internal FaceBoundaryUse IndexPolygonEdge(ulong loopId, StepVertex from, StepVertex to, double tolerance)
        {
            var reversed = from.Id > to.Id;
            var (first, last) = reversed ? (to, from) : (from, to);
            var key = (first.Id, last.Id);
            if (!_polygonEdges.TryGetValue(key, out var index))
            {
                if (last.Point.OffsetFrom(first.Point).Length <= tolerance ||
                    !LineSegment3d.TryCreate(first.Point, last.Point, out var segment))
                    throw new StepGeometryException(loopId, "The polygon loop has a side of no length within tolerance.");
                index = Edges.Count;
                _polygonEdges.Add(key, index);
                AddEdge(new(BrepConverter.WriteCurve(segment), 0, 1, IndexVertex(first), IndexVertex(last), false, null));
            }
            return new(index, reversed);
        }

        private void AddEdge(EdgeRecord edge)
        {
            Edges.Add(edge);
            Modeled.Add(new(BrepConverter.ReadCurve(edge.Curve), new(edge.Start, edge.End)));
        }
    }
}
