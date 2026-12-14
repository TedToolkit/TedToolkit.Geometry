using System.Collections.Immutable;
using System.Globalization;
using System.Runtime.ExceptionServices;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tess;

public static partial class BrepTessellator
{
    /// <summary>Builds a welded B-rep mesh for geometric analysis or mesh export.</summary>
    /// <param name="record">The portable body. All faces and lower-dimensional geometry are included.</param>
    /// <param name="specification">The chord error, side length and triangle angle criteria.</param>
    /// <param name="modelSize">The body's bounding box diagonal in model units, used to set the chord error floor.</param>
    /// <param name="maximumSideLengthAt">An optional model-space size field. Positive finite results tighten the
    /// active side target. The function should return the same result for repeated evaluations at a point.</param>
    /// <returns>A mesh with shared B-rep edge vertices and any approximation or shaping limits encountered.</returns>
    /// <remarks>Faces are refined against the active targets unless the specification uses compact authored planes.
    /// Sharp boundary corners can
    /// retain angles below the requested minimum. The effective chord error is at least one millionth of a positive model size.
    /// An independently owned wire that cannot be sampled has no nodes and is listed in <see cref="BrepMesh.UnsampledEdges"/>.</remarks>
    /// <exception cref="ArgumentNullException">The record or specification is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The model size is infinite and positive.</exception>
    /// <exception cref="ArgumentException">The B-rep cannot be reconstructed.</exception>
    /// <exception cref="NotSupportedException">A face has an unsupported chart.</exception>
    /// <exception cref="ArithmeticException">An edge needed by a face or a face chart cannot be evaluated with finite values.</exception>
    public static BrepMesh CreateMesh(BrepRecord record, BrepMeshSpecification specification, double modelSize,
        Func<Point3d, double>? maximumSideLengthAt = null) =>
        BuildQualityMesh(record, QualityMeshOptions(specification, modelSize, maximumSideLengthAt, includeCornerNormals: false)).Mesh;

    /// <summary>Prepares a reusable quality mesh plan with normals from each source face.</summary>
    /// <param name="record">The portable body. All faces and lower-dimensional geometry are included.</param>
    /// <param name="specification">The chord error, side length and triangle angle criteria.</param>
    /// <param name="modelSize">The body's bounding box diagonal in model units, used to set the chord error floor.</param>
    /// <param name="maximumSideLengthAt">An optional model-space size field. Positive finite results tighten the
    /// active side target. The function should return the same result for repeated evaluations at a point.</param>
    /// <returns>An immutable plan with welded connectivity and approximation and shaping diagnostics.
    /// Evaluating it supplies oriented normals for each triangle corner in its source face.</returns>
    /// <remarks>Uses the same quality criteria and shared edge samples as <see cref="CreateMesh"/>.
    /// Corners on either side of a crease can have different normals while sharing a vertex index.
    /// A normal is absent where neither the surface nor its incident facets supply a unit direction.
    /// Evaluation retains any independently owned wire sampling refusals in <see cref="BrepMesh.UnsampledEdges"/>.</remarks>
    /// <exception cref="ArgumentNullException">The record or specification is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The model size is infinite and positive.</exception>
    /// <exception cref="ArgumentException">The B-rep cannot be reconstructed.</exception>
    /// <exception cref="NotSupportedException">A face has an unsupported chart.</exception>
    /// <exception cref="ArithmeticException">An edge needed by a face or a face chart cannot be evaluated with finite values.</exception>
    public static BrepTessellationPlan PrepareQualityMesh(BrepRecord record, BrepMeshSpecification specification, double modelSize,
        Func<Point3d, double>? maximumSideLengthAt = null)
    {
        var (plan, mesh) = BuildQualityMesh(record,
            QualityMeshOptions(specification, modelSize, maximumSideLengthAt, includeCornerNormals: true));
        return plan.Capture(mesh);
    }

    private static (Plan Plan, BrepMesh Mesh) BuildQualityMesh(BrepRecord record, BrepTessellationOptions options)
    {
        ArgumentNullException.ThrowIfNull(record);
        var wires = ReadQualityWires(ref record);
        try
        {
            var body = BrepConverter.ToKernel(record);
            if (wires is not null && options is { MaximumEdgeLength: null, MaximumEdgeLengthAt: null, MinimumTriangleAngleRadians: not null } &&
                HasClosedQualityFaceBoundary(body, wires))
                wires = wires with { HasClosedFaceBoundary = true };
            return new Plan(body, options: options, keepTriangleParameters: options.IncludeCornerNormals, qualityWires: wires)
                .BuildQuality();
        }
        catch (QualitySizeFieldFailure failure)
        {
            ExceptionDispatchInfo.Throw(failure.Original);
            throw;
        }
    }

    private sealed record QualityWires(HashSet<int> Edges, Dictionary<int, string> KnownFailures)
    {
        internal bool HasClosedFaceBoundary { get; init; }
    }

    // Quality shaping operates on a closed face boundary. An independently owned exterior
    // wire has its own samples and does not participate in the oriented triangle incidence.
    private static bool HasClosedQualityFaceBoundary(Brep body, QualityWires wires)
    {
        if (body.Faces.IsEmpty || body.Regions.Length < 2 || body.GetMaterialCensus().SolidCount == 0)
            return false;

        const byte face = 1;
        const byte wire = 2;
        var edgeOwners = new byte[body.Edges.Length];
        var vertexOwners = new byte[body.Vertices.Length];
        var faceSides = new int[2 * body.Faces.Length];
        var mates = new int[body.Shells.Length];
        Array.Fill(faceSides, -1);
        Array.Fill(mates, -1);
        var directions = new Dictionary<BrepEdgeId, int>();
        var freeCount = 0;
        for (var shellIndex = 0; shellIndex < body.Shells.Length; shellIndex++)
        {
            var shell = body.Shells[shellIndex];
            if (shell.Vertex.HasValue)
                return false;
            if (shell.Faces.IsEmpty)
            {
                if (shell.WireEdges.IsEmpty || !body.GetRegion(shell.Region).IsExterior)
                    return false;
                foreach (var id in shell.WireEdges)
                {
                    var edge = body.GetEdge(id);
                    if (edgeOwners[id.Index] != 0 || !wires.Edges.Contains(id.Index) || !body.GetRadialEdgeUses(id).IsEmpty ||
                        edge.StartVertex is not { } start || edge.EndVertex is not { } end)
                        return false;
                    edgeOwners[id.Index] = wire;
                    vertexOwners[start.Index] |= wire;
                    vertexOwners[end.Index] |= wire;
                    freeCount++;
                }
                continue;
            }

            if (!shell.WireEdges.IsEmpty || shell.AuthoredFaces.Length != shell.Faces.Length)
                return false;
            directions.Clear();
            foreach (var side in shell.Faces)
            {
                var index = 2 * side.Face.Index + (side.IsReversed ? 1 : 0);
                if (faceSides[index] >= 0 || !AddFaceLoops(side))
                    return false;
                faceSides[index] = shellIndex;
            }
            if (directions.Count == 0 || directions.Values.Any(uses => uses != 3))
                return false;
        }

        if (freeCount != wires.Edges.Count || vertexOwners.Any(owner => owner is not (face or wire)))
            return false;
        for (var edge = 0; edge < edgeOwners.Length; edge++)
            if (edgeOwners[edge] == 0 || edgeOwners[edge] == face && body.GetRadialEdgeUses(new(edge)).Length != 2)
                return false;
        for (var i = 0; i < faceSides.Length; i += 2)
        {
            var first = faceSides[i];
            var second = faceSides[i + 1];
            if (first < 0 || second < 0 || first == second || !SetMate(first, second) || !SetMate(second, first))
                return false;
            var firstRegion = body.GetRegion(body.Shells[first].Region);
            var secondRegion = body.GetRegion(body.Shells[second].Region);
            if (firstRegion.IsVoid == secondRegion.IsVoid || IsOuter(firstRegion, first) == IsOuter(secondRegion, second))
                return false;
        }
        return true;

        bool AddFaceLoops(BrepFaceUse side)
        {
            var loops = body.GetFace(side.Face).Loops;
            if (loops.IsEmpty || body.GetLoop(loops[0]).Edges.IsEmpty)
                return false;
            foreach (var loopId in loops)
            {
                var loop = body.GetLoop(loopId);
                if (loop.Vertex is { } point)
                    vertexOwners[point.Index] |= face;
                BrepVertexId? first = null, previous = null;
                for (var i = 0; i < loop.TrimCount; i++)
                {
                    var trim = loop.GetTrim(i);
                    var start = trim.SingularVertex;
                    var end = start;
                    if (trim.Edge is { } id)
                    {
                        var edge = body.GetEdge(id);
                        if (edgeOwners[id.Index] == wire || !(edge.Interval.Min < edge.Interval.Max))
                            return false;
                        (start, end) = trim.IsReversed ? (edge.EndVertex, edge.StartVertex) : (edge.StartVertex, edge.EndVertex);
                        var direction = trim.IsReversed == side.IsReversed ? 1 : 2;
                        var uses = directions.GetValueOrDefault(id);
                        if ((uses & direction) != 0)
                            return false;
                        directions[id] = uses | direction;
                        edgeOwners[id.Index] = face;
                    }
                    if (start is not { } a || end is not { } b || previous is { } before && before != a)
                        return false;
                    vertexOwners[a.Index] |= face;
                    vertexOwners[b.Index] |= face;
                    first ??= a;
                    previous = b;
                }
                if (previous != first)
                    return false;
            }
            return true;
        }

        bool SetMate(int shell, int mate)
        {
            if (mates[shell] >= 0 && mates[shell] != mate)
                return false;
            mates[shell] = mate;
            return true;
        }

        static bool IsOuter(BrepRegion region, int shell) => !region.IsExterior && region.Shells[0].Index == shell;
    }

    private static QualityWires? ReadQualityWires(ref BrepRecord record)
    {
        if (record.Edges.IsDefaultOrEmpty || record.Shells.IsDefaultOrEmpty)
            return null;
        var wires = new HashSet<int>();
        foreach (var shell in record.Shells)
            if (shell is { WireEdges.IsDefaultOrEmpty: false })
                foreach (var index in shell.WireEdges)
                    if ((uint)index < (uint)record.Edges.Length && record.Edges[index] is { } edge &&
                        (edge.Uses is not { } radial || radial.IsDefaultOrEmpty))
                        wires.Add(index);
        if (wires.Count == 0)
            return null;

        // A face's loop is authoritative even when the optional radial order is absent or wrong.
        if (!record.Loops.IsDefault)
            foreach (var loop in record.Loops)
                if (loop is { Trims.IsDefault: false })
                    foreach (var trim in loop.Trims)
                        if (trim?.Edge is int index)
                            wires.Remove(index);
        if (wires.Count == 0)
            return null;

        // Keep the authored carrier and topology available to ordinary validation. A collapsed
        // range can stay unchanged. A finite reversed range requires a private ascending copy.
        var reasons = new Dictionary<int, string>();
        ImmutableArray<EdgeRecord>.Builder? repaired = null;
        foreach (var index in wires.Order())
        {
            var edge = record.Edges[index];
            if (edge.Start < edge.End || !double.IsFinite(edge.Start - edge.End))
                continue;
            reasons.Add(index, string.Create(CultureInfo.InvariantCulture,
                $"The edge interval [{edge.Start:R}, {edge.End:R}] must be finite and increasing."));
            if (edge.Start == edge.End)
                continue;
            repaired ??= record.Edges.ToBuilder();
            repaired[index] = edge with { Start = edge.End, End = edge.Start };
        }
        if (repaired is not null)
            record = record with { Edges = repaired.MoveToImmutable() };
        return new(wires, reasons);
    }

    private sealed class QualitySizeFieldFailure(Exception original) : Exception(original.Message, original)
    {
        internal Exception Original { get; } = original;
    }

    private static BrepTessellationOptions QualityMeshOptions(BrepMeshSpecification specification, double modelSize,
        Func<Point3d, double>? maximumSideLengthAt, bool includeCornerNormals)
    {
        ArgumentNullException.ThrowIfNull(specification);
        var chord = new MeshTolerance(specification.ChordTolerance).ToOptions(modelSize).ChordTolerance;
        return new(chord, maximumEdgeLength: specification.MaximumSideLength)
        {
            UseFaceSizing = true,
            UseQualityMeshSizing = true,
            CompactPlanarFaces = specification.CompactPlanarFaces,
            MinimumTriangleAngleRadians = specification.MinimumAngleRadians,
            MaximumEdgeLengthAt = maximumSideLengthAt is null ? null : MeasureAt,
            IncludeCornerNormals = includeCornerNormals,
        };

        double MeasureAt(Point3d point)
        {
            try
            {
                return maximumSideLengthAt!(point);
            }
            catch (Exception error) when (error is ArithmeticException or NotSupportedException or ArgumentOutOfRangeException)
            {
                // Caller exceptions must pass through the free-wire geometry refusal handler.
                throw new QualitySizeFieldFailure(error);
            }
        }
    }

    private sealed partial class Plan
    {
        private void SampleQualityWire(BrepEdgeId id, QualityWires wires, Dictionary<int, string> failures)
        {
            if (!wires.Edges.Contains(id.Index) || options is null)
            {
                _ = SampleEdge(id);
                return;
            }
            if (!_edges[id.Index].Vertices.IsDefault)
                return;
            if (wires.KnownFailures.TryGetValue(id.Index, out var reason))
            {
                Refuse(reason);
                return;
            }

            var edge = body.GetEdge(id);
            AdaptiveEdgeSampling.EdgeSample[] nodes;
            BrepEdgeSamplingLimit? limit;
            try
            {
                nodes = ReadAdaptiveSamples(id, edge, options, out limit);
            }
            catch (Exception error) when (IsGeometryRefusal(error))
            {
                Refuse(error.Message);
                return;
            }
            // Sampling is separate from indexing, so a refusal cannot publish a partial edge
            // or discard a vertex already allocated by a face, another wire or a point shell.
            _edges[id.Index] = AppendAdaptiveSamples(edge, nodes, limit);

            void Refuse(string message)
            {
                _edges[id.Index] = new([], null);
                failures.Add(id.Index, message);
            }
        }
    }
}
