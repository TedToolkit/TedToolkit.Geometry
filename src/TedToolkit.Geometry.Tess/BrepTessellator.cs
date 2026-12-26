// SPDX-License-Identifier: Apache-2.0
// The shared-edge, per-face UV plan follows SolidCore's solidcore-tess design.

using System.Collections.Immutable;
using System.Runtime.ExceptionServices;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tess;

/// <summary>An oriented triangle with its source B-rep face index.</summary>
public readonly record struct MeshTriangle(int A, int B, int C, int Face);

/// <summary>Contains the oriented unit normals at the three corners of a mesh triangle.</summary>
/// <param name="A">The normal at the triangle's first vertex.</param>
/// <param name="B">The normal at the triangle's second vertex.</param>
/// <param name="C">The normal at the triangle's third vertex.</param>
/// <remarks>A null direction identifies a corner whose surface limit and incident facets give no unit normal.</remarks>
public readonly record struct MeshTriangleNormals(Vector3d? A, Vector3d? B, Vector3d? C);

/// <summary>An indexed mesh and the shared sample indices for each B-rep edge.</summary>
public sealed partial record BrepMesh(ImmutableArray<Coordinate3> Vertices, ImmutableArray<MeshTriangle> Triangles,
    ImmutableArray<ImmutableArray<int>> EdgeVertices)
{
    /// <summary>Gets the mesh vertex index of each topological vertex in the complete topology mesh.</summary>
    /// <remarks>A null entry designates a vertex absent from the geometry included in the mesh.</remarks>
    public ImmutableArray<int?> TopologicalVertices { get; init; } = [];

    /// <summary>Gets the normal triples in <see cref="Triangles"/> order when requested, or an empty array otherwise.</summary>
    public ImmutableArray<MeshTriangleNormals> CornerNormals { get; init; } = [];

    /// <summary>Gets per-face pole vertices where exact corner normal evaluation fell back to incident facets.</summary>
    /// <remarks>Populated with <see cref="BrepTessellationOptions.IncludeCornerNormals"/>.</remarks>
    public ImmutableArray<BrepPoleNormalFallback> PoleNormalFallbacks { get; init; } = [];

    /// <summary>Gets the shared edges that reached a subdivision limit before satisfying the adaptive sampling criteria.</summary>
    public ImmutableArray<BrepEdgeSamplingLimit> EdgeSamplingLimits { get; init; } = [];

    /// <summary>Gets the faces with a refinement limit or a measured residual on retained triangles.</summary>
    public ImmutableArray<BrepFaceRefinementLimit> FaceRefinementLimits { get; init; } = [];

    /// <summary>Gets the faces retained at the available model-space triangle quality.</summary>
    public ImmutableArray<BrepFaceShapingLimit> FaceShapingLimits { get; init; } = [];
}

/// <summary>Tessellates supported B-rep boundary charts with shared spatial edge samples.</summary>
public static partial class BrepTessellator
{
    // solidcore-tess/src/mesher/mod.rs::boundary keeps exact pole checks on cylindrical charts.
    // Their generators connect distinct rims even when an authored vertex tolerance covers the axial span.
    internal static bool UsesVertexToleranceForBoundaryPoles(BrepFace face) =>
        face.SurfaceLabel is not CylinderFaceLabel { Radius: > 0 and < double.PositiveInfinity };

    /// <summary>Builds an indexed mesh of the material boundary.</summary>
    /// <param name="record">The portable body.</param>
    /// <param name="curvedEdgeSegments">The number of uniform parameter segments on each curved edge, at least three.</param>
    /// <returns>An outward-wound mesh with source face and edge indices.</returns>
    /// <remarks>Planar faces use the sampled boundary loops as triangulation constraints.
    /// Nonplanar faces use four-sided UV charts with matching opposite sides.
    /// A straight segment uses its endpoints. The resolution parameter sets sample count.</remarks>
    /// <exception cref="ArgumentException">The B-rep cannot be reconstructed.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The segment count is below three.</exception>
    /// <exception cref="NotSupportedException">A material boundary face has a chart this tessellator cannot fill.</exception>
    public static BrepMesh Tessellate(BrepRecord record, int curvedEdgeSegments = 128)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(curvedEdgeSegments, 3);
        return new Plan(BrepConverter.ToKernel(record), curvedEdgeSegments).Build(includeOpenGeometry: false);
    }

    /// <summary>Meshes each face once and indexes wire edges and standalone vertices.</summary>
    /// <param name="record">The portable body, including sheets or lower-dimensional shells.</param>
    /// <param name="curvedEdgeSegments">The uniform parameter segment count on each curved edge, at least three.</param>
    /// <returns>A mesh with per-face triangle indices, per-edge samples, and topological vertex indices.</returns>
    /// <remarks>Material boundaries are wound outward. Remaining faces use their natural UV orientation.
    /// Planar boundaries retain their sampled constraints. A vertex loop contributes a point and has no area.
    /// Straight edges use their endpoints. Standalone polylines also retain their authored interior vertices.</remarks>
    /// <exception cref="ArgumentException">The B-rep cannot be reconstructed.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The segment count is below three.</exception>
    /// <exception cref="NotSupportedException">A face has a chart this tessellator cannot fill.</exception>
    public static BrepMesh TessellateAll(BrepRecord record, int curvedEdgeSegments = 128)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(curvedEdgeSegments, 3);
        return new Plan(BrepConverter.ToKernel(record), curvedEdgeSegments).Build(includeOpenGeometry: true);
    }

    /// <summary>Meshes the material boundary using adaptively sampled edges.</summary>
    /// <param name="record">The portable body.</param>
    /// <param name="options">The criteria for sampling each shared edge.</param>
    /// <returns>The indexed mesh and any limits encountered during edge subdivision.</returns>
    /// <remarks>Curved faces use boundary-constrained chart triangulation when the sampled sides do not form a compatible grid.
    /// Constrained face charts refine shared edge samples where boundary chords cross.
    /// A persistent contact within the chord tolerance can share one vertex across its incident edges.
    /// Face refinement can cut a winding periodic boundary and weld its two seam copies.
    /// On crowded faces the shared edge facet angle may be relaxed while the chord and side length limits still apply.</remarks>
    /// <exception cref="ArgumentNullException">The record or options are null.</exception>
    /// <exception cref="ArgumentException">The B-rep cannot be reconstructed.</exception>
    /// <exception cref="NotSupportedException">A material boundary face has an unsupported chart.</exception>
    /// <exception cref="ArithmeticException">An edge cannot be evaluated with finite values.</exception>
    public static BrepMesh Tessellate(BrepRecord record, BrepTessellationOptions options)
    {
        ArgumentNullException.ThrowIfNull(options);
        return new Plan(BrepConverter.ToKernel(record), options: options).Build(includeOpenGeometry: false);
    }

    /// <summary>Meshes each face once and adaptively samples shared and wire edges.</summary>
    /// <param name="record">The portable body, including sheets or lower-dimensional shells.</param>
    /// <param name="options">The criteria for sampling each shared edge.</param>
    /// <returns>The indexed mesh, topological vertex indices, and any limits encountered during edge subdivision.</returns>
    /// <remarks>Curved faces use boundary-constrained chart triangulation when the sampled sides do not form a compatible grid.
    /// Constrained face charts refine shared edge samples where boundary chords cross.
    /// A persistent contact within the chord tolerance can share one vertex across its incident edges.
    /// Face refinement can cut a winding periodic boundary and weld its two seam copies.
    /// On crowded faces the shared edge facet angle may be relaxed while the chord and side length limits still apply.</remarks>
    /// <exception cref="ArgumentNullException">The record or options are null.</exception>
    /// <exception cref="ArgumentException">The B-rep cannot be reconstructed.</exception>
    /// <exception cref="NotSupportedException">A face has an unsupported chart.</exception>
    /// <exception cref="ArithmeticException">An edge cannot be evaluated with finite values.</exception>
    public static BrepMesh TessellateAll(BrepRecord record, BrepTessellationOptions options)
    {
        ArgumentNullException.ThrowIfNull(options);
        return new Plan(BrepConverter.ToKernel(record), options: options).Build(includeOpenGeometry: true);
    }

    // SolidCore's edges.rs::insert stages the whole edge update before enforcing the node budget.
    internal static (bool Fits, bool Added) TryCommitBoundarySplitBatch(int existingCount,
        IEnumerable<AdaptiveEdgeSampling.EdgeSample> candidates,
        ref SortedDictionary<double, AdaptiveEdgeSampling.EdgeSample>? splitSamples)
    {
        SortedDictionary<double, AdaptiveEdgeSampling.EdgeSample>? staged = null;
        foreach (var sample in candidates)
        {
            if (splitSamples?.ContainsKey(sample.Fraction) == true || staged?.ContainsKey(sample.Fraction) == true)
                continue;
            if (existingCount >= AdaptiveEdgeSampling.MaxSamples)
                return (false, false);
            (staged ??= []).Add(sample.Fraction, sample);
            existingCount++;
        }

        if (staged is null)
            return (true, false);
        if (splitSamples is null)
            splitSamples = staged;
        else
            foreach (var (fraction, sample) in staged)
                splitSamples.Add(fraction, sample);
        return (true, true);
    }

    // SolidCraft #18783. Keep solidcore-tess/src/mesher/mod.rs's curved-face sag
    // refinement when STEP conversion puts a trim just past a cylindrical seam.
    // The two independently converted sides can each contribute endpoint roundoff.
    internal static bool TryMatchCylinderSeam(BrepFace face, Point2d sample, Point3d held, double reach, out Point2d matched)
    {
        matched = default;
        if (face.SurfaceLabel is not CylinderFaceLabel { Radius: > 0 and < double.PositiveInfinity } cylinder ||
            !(reach > 0 && reach < cylinder.Radius / 8) ||
            face.Surface is not { DegreeU: 2, DegreeV: 1 } surface || !sample.IsFinite || !held.IsFinite)
            return false;
        var chart = surface.ActiveSurfaceBounds;
        var side = chart.U.Clamp(sample.X);
        if (!chart.V.Contains(sample.Y) || side == sample.X ||
            Math.Abs(sample.X - side) > SurfaceChartPoles.BoundedEndpointRoundoff(chart.U, 2) ||
            PeriodicFaceChart.FromSurface(surface) is not { UPeriod: > 0, VPeriod: 0 } ||
            !surface.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)))
            return false;

        var clamped = new Point2d(side, sample.Y);
        if (!surface.TryGetPointBounds(clamped, out var box))
            return false;
        var lifted = new RoundedVector3d(new(box.Min.X, box.Max.X), new(box.Min.Y, box.Max.Y), new(box.Min.Z, box.Max.Z));
        var gap = (lifted - new RoundedVector3d(held)).ScaledLength().High;
        if (!(gap <= reach))
            return false;
        matched = clamped;
        return true;
    }

    private sealed partial class Plan(Brep body, int curvedEdgeSegments = 0, BrepTessellationOptions? options = null, Refusals? refusals = null,
        bool keepTriangleParameters = false, QualityWires? qualityWires = null)
    {
        private const int MaxBoundarySplitRounds = 16;
        private const int MaxBoundarySnapRounds = 8;
        private readonly List<Coordinate3> _vertices = [];
        private readonly List<MeshTriangle> _triangles = [];
        private readonly List<TriangleParameters>? _triangleParameters = keepTriangleParameters || options is { IncludeCornerNormals: true } ||
            options is not null && (body.IsManifoldSolid || qualityWires is { HasClosedFaceBoundary: true }) ? [] : null;
        private readonly int[] _topologicalVertices = Enumerable.Repeat(-1, body.Vertices.Length).ToArray();
        private readonly SampledEdge[] _edges = new SampledEdge[body.Edges.Length];
        private readonly Dictionary<int, int> _coincident = [];
        private readonly List<BrepEdgeSamplingLimit> _samplingLimits = [];
        private readonly List<BrepFaceRefinementLimit> _faceLimits = [];
        private readonly List<BrepFaceShapingLimit> _shapingLimits = [];
        private readonly HashSet<EdgeSplit> _requestedSplits = [];
        private readonly HashSet<EdgeSplit> _requiredBoundarySplits = [];
        private readonly Dictionary<CrossingSpans, EdgeSplit> _boundaryCrossings = [];
        private readonly List<BoundarySnap> _requestedSnaps = [];
        private readonly HashSet<Coordinate3> _snapPositions = [];
        private readonly Dictionary<Coordinate3, int> _snapVertices = [];
        private Dictionary<int, SortedDictionary<double, AdaptiveEdgeSampling.EdgeSample>> _splitSamples = [];
        private readonly SurfaceMeshSizing.MeshSizes? _sizes = options is
            { UseFaceSizing: true } or { UsesFaceRefinement: true } or { CompactPlanarFaces: true }
            ? SurfaceMeshSizing.Measure(body, options, refusals?.Edges.Keys.ToHashSet(), refusals?.Faces.Keys.ToHashSet(),
                refusals?.EdgeExtentProbes) : null;
        private AdaptiveEdgeRead[]? _strictEdgeReads;
        private bool _requestBoundarySplits;
        private bool _requestBoundarySnaps;
        private int? _crossingFace;
        private (int Face, string Reason)? _requiredBoundary;

        internal BrepMesh Build(bool includeOpenGeometry, bool allowEmptyFaces = false, bool evaluateNormals = true)
        {
            var orientations = ReadMeshOrientations(body);
            // Strict size callbacks keep their serial invocation order.
            var parallelStrict = refusals is null && options is { MaximumPlanningDegreeOfParallelism: > 1, MaximumEdgeLengthAt: null }
                ? options : null;
            var angularEdges = refusals is null && _guideStations.Count == 0 &&
                options is { FacetAngleRadians: not null, MinimumTriangleAngleRadians: null, MaximumEdgeLengthAt: null }
                ? options : null;
            var strictFaceEdges = parallelStrict is null && angularEdges is null
                ? null : CollectStrictFaceEdges(orientations, includeOpenGeometry);
            if (angularEdges is not null && strictFaceEdges is { Count: > 0 })
                _strictEdgeReads = ReadCrowdedFacetAngles(strictFaceEdges, orientations, includeOpenGeometry, angularEdges);
            var shapingRounds = 0;
            var repairRounds = 0;
            var snapRounds = 0;
            var requiredRounds = 0;
            var foldedBoundaryRounds = 0;
            var triedResidualBoundary = false;
            var separatedDiagonals = false;
            Dictionary<int, SortedDictionary<double, AdaptiveEdgeSampling.EdgeSample>>? priorBoundaryStations = null;
            int[] priorSeamCuts = [];
            ResidualBoundaryTrial? pendingResidualBoundary = null;
            var maySplitSharedBoundary = options is
                { RefineSurfaceInterior: true, UseStructuredFaceGrids: false, FacetAngleRadians: null,
                    MinimumTriangleAngleRadians: null, MaximumEdgeLengthAt: null } &&
                body.IsManifoldSolid && !_readAuthoredGuideTrimParameters &&
                body.Shells.ToArray().All(shell => shell.Vertex is null && shell.WireEdges.IsEmpty);
            while (true)
            {
                _requestBoundarySplits = options?.MinimumTriangleAngleRadians is not null && shapingRounds < MaxBoundarySplitRounds;
                _requestBoundarySnaps = repairRounds >= MaxBoundarySplitRounds;
                if (priorBoundaryStations is not null)
                {
                    if (!TryCompleteSharedBoundaryRound())
                    {
                        // The trial began with no refusals. Replay the previously completed stations once.
                        _splitSamples = priorBoundaryStations;
                        priorBoundaryStations = null;
                        pendingResidualBoundary = null;
                        foreach (var face in _seamCuts.Keys.Except(priorSeamCuts).ToArray())
                            _seamCuts.Remove(face);
                        refusals?.Faces.Clear();
                        refusals?.Edges.Clear();
                        maySplitSharedBoundary = false;
                        ClearRound();
                        continue;
                    }

                    priorBoundaryStations = null;
                    pendingResidualBoundary = null;
                    separatedDiagonals = true;
                }
                else if (FillRound())
                {
                    ClearRound();
                    continue;
                }
                if (_requiredBoundary is { } required)
                {
                    if (requiredRounds++ >= MaxBoundarySplitRounds || !AddSplitSamples(_requiredBoundarySplits, exact: true))
                    {
                        RefuseFace(required.Face, required.Reason);
                        requiredRounds = 0;
                    }
                }
                else if (_crossingFace is { } crossingFace)
                {
                    if (!_requestBoundarySnaps)
                        repairRounds = AddSplitSamples(_boundaryCrossings.Values, exact: true) ? repairRounds + 1 : MaxBoundarySplitRounds;
                    else if (snapRounds++ >= MaxBoundarySnapRounds || !AddSnappedSamples())
                    {
                        const string reason = "sampled boundary chords still intersect after edge refinement and contact repair";
                        if (refusals is null || !refusals.CrossingBoundaries.TryGetValue(crossingFace, out var boundary) || boundary is null)
                            RefuseFace(crossingFace, reason);
                        else
                            refusals.CrossingFaces.Add(crossingFace, new(crossingFace, reason));
                        repairRounds = 0;
                        snapRounds = 0;
                    }
                }
                else if (_requestBoundarySplits && AddSplitSamples(_requestedSplits, exact: false))
                {
                    shapingRounds++;
                    repairRounds = 0;
                    snapRounds = 0;
                    requiredRounds = 0;
                }
                else
                {
                    if (!separatedDiagonals && FinishFixedFacetCoverage() is { } refused)
                        RefuseFace(refused.Face, refused.Reason);
                    else
                    {
                        var tryFolded = foldedBoundaryRounds < MaxBoundarySplitRounds;
                        if (!maySplitSharedBoundary || !tryFolded && triedResidualBoundary ||
                            HasSamplingRefusals() || _snapPositions.Count != 0 || _coincident.Count != 0 ||
                            !(tryFolded ? _faceLimits.Any(HasFixedBoundaryLimit) :
                                _faceLimits.Any(limit => HasFixedChordResidual(limit) || HasFixedIntrinsicChordResidual(limit))))
                            break;
                        if (!separatedDiagonals)
                            SeparateSharedDiagonals(_triangleParameters!);
                        separatedDiagonals = true;
                        if (StageSharedBoundarySplits(tryFolded, !triedResidualBoundary) is not { } staged)
                            break;
                        priorBoundaryStations = _splitSamples;
                        priorSeamCuts = _seamCuts.Keys.ToArray();
                        _splitSamples = staged.Stations;
                        pendingResidualBoundary = staged.Residual;
                        if (pendingResidualBoundary is null or { IsFold: true })
                            foldedBoundaryRounds++;
                        else
                            triedResidualBoundary = true;
                        separatedDiagonals = false;
                    }
                }

                ClearRound();
            }

            if (!allowEmptyFaces && refusals is not null && refusals.Faces.Count == orientations.Length && orientations.Length > 0)
                throw Unsupported(0, refusals.Faces[0].Reason);

            bool FillRound()
            {
                FaceBoundaryRead[]? boundaryReads = null;
                if (refusals is not null)
                {
                    PrepareAvailableEdges(refusals);
                    if (options is { MaximumPlanningDegreeOfParallelism: > 1 } settings && orientations.Length > 1)
                        boundaryReads = ReadFaceBoundaries(refusals, orientations, includeOpenGeometry, settings.MaximumPlanningDegreeOfParallelism);
                }
                else if (_strictEdgeReads is null && parallelStrict is not null && strictFaceEdges is { Count: > 1 })
                    _strictEdgeReads = ReadAdaptiveEdges(strictFaceEdges, parallelStrict, deferFailures: true);
                for (var index = 0; index < orientations.Length; index++)
                {
                    if (!includeOpenGeometry && orientations[index] == 0)
                        continue;
                    if (refusals is not null)
                    {
                        if (refusals.Faces.ContainsKey(index))
                            continue;
                        var reading = boundaryReads is null ? new FaceBoundaryRead(CheckFaceBoundary(new(index)), null) : boundaryReads[index];
                        if (reading.Failure is { } failure)
                            ExceptionDispatchInfo.Throw(failure);
                        if (reading.Refusal is { } refusal)
                        {
                            refusals.Faces.Add(index, refusal);
                            continue;
                        }
                    }
                    if (Math.Abs(orientations[index]) > 1)
                        throw Unsupported(index, "inconsistent material sides");
                    try
                    {
                        Fill(new(index), orientations);
                    }
                    catch (Exception error) when (refusals is not null && IsGeometryRefusal(error))
                    {
                        var reason = refusals.CrossingFaces.TryGetValue(index, out var crossing) ? crossing.Reason : error.Message;
                        refusals.Faces.Add(index, new(index, null, reason));
                        return true;
                    }
                }
                return false;
            }

            bool HasSamplingRefusals() => refusals is { Faces.Count: > 0 } or { Edges.Count: > 0 } or { CrossingFaces.Count: > 0 };

            bool TryCompleteSharedBoundaryRound()
            {
                try
                {
                    if (FillRound() || HasSamplingRefusals() || _requiredBoundary is not null || _crossingFace is not null ||
                        _coincident.Count != 0 || FinishFixedFacetCoverage() is not null)
                        return false;
                    SeparateSharedDiagonals(_triangleParameters!);
                    return HasCompleteTriangleIncidence() &&
                        (pendingResidualBoundary is null || AcceptResidualBoundaryTrial(pendingResidualBoundary, orientations));
                }
                catch (Exception error) when (IsGeometryRefusal(error))
                {
                    return false;
                }
            }

            void RefuseFace(int face, string reason)
            {
                if (refusals is null)
                    throw Unsupported(face, reason);
                refusals.Faces.TryAdd(face, new(face, null, reason));
            }

            // Rebuild with one authoritative sample sequence per shared edge.
            void ClearRound()
            {
                _vertices.Clear();
                _triangles.Clear();
                _triangleParameters?.Clear();
                _topologicalVertices.AsSpan().Fill(-1);
                _edges.AsSpan().Clear();
                _strictEdgeReads = null;
                _coincident.Clear();
                _fixedFacetFaces?.Clear();
                _samplingLimits.Clear();
                _faceLimits.Clear();
                _shapingLimits.Clear();
                _requestedSplits.Clear();
                _boundaryCrossings.Clear();
                _requestedSnaps.Clear();
                _snapVertices.Clear();
                _crossingFace = null;
                _requiredBoundary = null;
                _requiredBoundarySplits.Clear();
            }

            var wireFailures = qualityWires is null ? null : new Dictionary<int, string>();
            if (includeOpenGeometry)
            {
                if (parallelStrict is not null)
                    _strictEdgeReads = ReadStrictWireEdges(parallelStrict);
                foreach (var shell in body.Shells)
                {
                    foreach (var wire in shell.WireEdges)
                        if (qualityWires is not null)
                            SampleQualityWire(wire, qualityWires, wireFailures!);
                        else
                            _ = SampleEdge(wire);
                    if (shell.Vertex is { } vertex)
                        _ = TopologicalVertex(vertex);
                }
                foreach (var face in body.Faces)
                    foreach (var loop in face.Loops)
                        if (body.GetLoop(loop).Vertex is { } vertex)
                            _ = TopologicalVertex(vertex);
            }

            if (!separatedDiagonals && _triangleParameters is not null &&
                (body.IsManifoldSolid || qualityWires is { HasClosedFaceBoundary: true }))
                SeparateSharedDiagonals(_triangleParameters);
            BrepMesh mesh = _coincident.Count == 0 ? new([.. _vertices], [.. _triangles],
                [.. _edges.Select(edge => edge.Vertices.IsDefault ? [] : edge.Vertices)])
            {
                TopologicalVertices = includeOpenGeometry ? [.. _topologicalVertices.Select(index => index < 0 ? (int?)null : index)] : [],
            } : WeldCoincidentSamples(includeOpenGeometry);
            mesh = mesh with { EdgeFaces = ReadEdgeFaces() };
            if (refusals is not null)
                mesh = mesh with
                {
                    UnmeshedFaces = [.. refusals.Faces.Values.OrderBy(item => item.Face)],
                    UnsampledEdges = [.. refusals.Edges.OrderBy(item => item.Key)
                        .Where(item => mesh.EdgeFaces[item.Key].IsEmpty).Select(item => new BrepUnsampledEdge(item.Key, item.Value))],
                    LenientFaces = [.. refusals.CrossingFaces.Values.Where(item => !refusals.Faces.ContainsKey(item.Face)).OrderBy(item => item.Face)],
                };
            else if (wireFailures is { Count: > 0 })
                mesh = mesh with { UnsampledEdges = [.. wireFailures.OrderBy(item => item.Key)
                    .Select(item => new BrepUnsampledEdge(item.Key, item.Value))] };
            if (evaluateNormals && options is { IncludeCornerNormals: true })
                mesh = EvaluateCornerNormals(body, mesh, orientations, _triangleParameters!, options.ChordTolerance);
            return _samplingLimits.Count == 0 && _faceLimits.Count == 0 && _shapingLimits.Count == 0 ? mesh : mesh with
            {
                EdgeSamplingLimits = [.. _samplingLimits.OrderBy(limit => limit.Edge)],
                FaceRefinementLimits = [.. _faceLimits],
                FaceShapingLimits = [.. _shapingLimits],
            };
        }

        private HashSet<int> CollectStrictFaceEdges(ReadOnlySpan<int> orientations, bool includeOpenGeometry)
        {
            var selected = new HashSet<int>();
            for (var i = 0; i < orientations.Length; i++)
            {
                var orientation = orientations[i];
                if (!includeOpenGeometry && orientation == 0)
                    continue;
                if (Math.Abs(orientation) > 1)
                    break;
                foreach (var id in body.GetFace(new(i)).Loops)
                {
                    var loop = body.GetLoop(id);
                    if (loop.Vertex is not null)
                        continue;
                    foreach (var use in loop.Edges)
                        selected.Add(use.Edge.Index);
                }
            }
            return selected;
        }

        private AdaptiveEdgeRead[]? ReadStrictWireEdges(BrepTessellationOptions settings)
        {
            var selected = new HashSet<int>();
            foreach (var shell in body.Shells)
                foreach (var wire in shell.WireEdges)
                    if (_edges[wire.Index].Vertices.IsDefault)
                        selected.Add(wire.Index);
            return selected.Count > 1 ? ReadAdaptiveEdges(selected, settings, deferFailures: true) : null;
        }

        private ImmutableArray<ImmutableArray<int>> ReadEdgeFaces()
        {
            var incidence = ImmutableArray.CreateBuilder<ImmutableArray<int>>(body.Edges.Length);
            for (var i = 0; i < body.Edges.Length; i++)
            {
                var faces = ImmutableArray.CreateBuilder<int>();
                foreach (var use in body.GetRadialEdgeUses(new(i)))
                    if (!faces.Contains(use.Face.Index))
                        faces.Add(use.Face.Index);
                incidence.Add(faces.ToImmutable());
            }
            return incidence.MoveToImmutable();
        }

        private BrepMesh WeldCoincidentSamples(bool includeOpenGeometry)
        {
            var remap = new int[_vertices.Count];
            var points = ImmutableArray.CreateBuilder<Coordinate3>(_vertices.Count - _coincident.Count);
            for (var i = 0; i < _vertices.Count; i++)
            {
                var root = CoincidentRoot(i);
                if (root == i)
                {
                    remap[i] = points.Count;
                    points.Add(_vertices[i]);
                }
                else
                    remap[i] = remap[root];
            }

            return new(points.MoveToImmutable(),
                [.. _triangles.Select(t => new MeshTriangle(remap[t.A], remap[t.B], remap[t.C], t.Face))],
                [.. _edges.Select(edge => edge.Vertices.IsDefault ? [] : edge.Vertices.Select(index => remap[index]).ToImmutableArray())])
            {
                TopologicalVertices = includeOpenGeometry
                    ? [.. _topologicalVertices.Select(index => index < 0 ? (int?)null : remap[index])]
                    : [],
            };
        }

        private int CoincidentRoot(int index)
        {
            while (_coincident.TryGetValue(index, out var parent))
            {
                if (_coincident.TryGetValue(parent, out var grandparent))
                    _coincident[index] = grandparent;
                index = parent;
            }
            return index;
        }

        private void Fill(BrepFaceId id, int[] orientations)
        {
            var reverse = orientations[id.Index] < 0;
            var face = body.GetFace(id);
            var loops = face.Loops.ToArray().Where(loop => body.GetLoop(loop).Vertex is null).ToArray();
            if (loops.Length == 1 && ReadNearPolePolyline(id, face, loops[0]) is { } nearPole)
            {
                if (nearPole.OutsideVertexZone)
                    throw Unsupported(id.Index, "the boundary loop winds around the surface because its near-pole side exceeds the held vertex tolerance or chord limit");
                if (options is null && TryFillFixedNearPolePolyline(id, nearPole, reverse))
                    return;
            }
            if (options is { UseQualityMeshSizing: true } quality && loops.Length > 1 && face.Plane is null)
                loops = OmitEmptyPoleLoops(id, face.Surface, loops, quality.ChordTolerance);
            if (options is { CompactPlanarFaces: true } && face.Plane is not null)
            {
                FillConstrained(id, loops, reverse, planar: true, refine: false, compact: true);
                return;
            }
            if (SurfaceMeshSizing.IsPlanar(face) &&
                (options is not { CompactPlanarFaces: true } || face.Plane is not null))
            {
                var refine = options is { UsesFaceRefinement: true, MaximumEdgeLength: not null } or
                    { MinimumTriangleAngleRadians: not null } or { MaximumEdgeLengthAt: not null };
                // A planar spline may carry both ends of a periodic chart or both UVs of a pole.
                var preserveChartCopies = face.Plane is null &&
                    (PeriodicFaceChart.FromSurface(face.Surface) != default || loops.Any(loopId =>
                    {
                        var loop = body.GetLoop(loopId);
                        return loop.TrimCount != loop.Edges.Length;
                    }));
                FillConstrained(id, loops, reverse, planar: !preserveChartCopies, refine);
                return;
            }
            if (options is { UsesFaceRefinement: true })
            {
                FillConstrained(id, loops, reverse, planar: false, refine: true);
                return;
            }
            if (options is null && loops.Length == 1 && ReadSphericalCap(id, face, loops[0]) is { } hemisphere)
            {
                FillConstrained(id, loops, reverse, planar: false, refine: false, fixedSphericalCap: hemisphere);
                return;
            }
            if (loops.Length == 1 && options is not { UseStructuredFaceGrids: true })
            {
                var loop = body.GetLoop(loops[0]);
                if (loop.TrimCount >= 4 && loop.TrimCount == loop.Edges.Length &&
                    ReadQuadrilateralSides(id, loops[0]) is { } sides)
                {
                    if (TryFillQuadrilateral(id, face, sides, reverse))
                        return;
                    if (options is null)
                        throw Unsupported(id.Index, "opposite sides or corner samples do not agree");
                }
            }
            if (TryFillCrossHoleCylinder(id, face, loops, orientations, reverse))
                return;
            if (loops.Length == 1 && ReadPocketSphere(id, face, loops[0], orientations) is { } pocket)
            {
                FillConstrained(id, loops, reverse, planar: false, refine: false, pocketSphere: pocket);
                return;
            }
            if (options is not null)
            {
                FillConstrained(id, loops, reverse, planar: false, refine: false);
                return;
            }
            if (loops.Length == 1 && TryFillFixedConeApex(id, face, loops[0], reverse))
                return;
            if (loops.Length == 1 && TryFillFixedCylindricalPatch(id, face, loops[0], reverse))
                return;
            if (loops.Length == 1 && ReadFixedSphereSettings(id, face, loops[0], orientations) is { } sphereSettings)
            {
                FillConstrained(id, loops, reverse, planar: false, refine: false,
                    fixedSphereSettings: sphereSettings.Options, fixedVoidSphereCenter: sphereSettings.VoidCenter);
                return;
            }
            throw Unsupported(id.Index, "the UV boundary is outside the supported face layouts");
        }

        private void FillConstrained(BrepFaceId face, BrepLoopId[] loops, bool reverse, bool planar, bool refine,
            BrepTessellationOptions? fixedSphereSettings = null, PocketSphere? pocketSphere = null,
            Point3d? fixedVoidSphereCenter = null, SphericalCapChart? fixedSphericalCap = null, bool compact = false)
        {
            var surfaceFace = body.GetFace(face);
            var heldBoundarySettings = fixedSphereSettings ?? pocketSphere?.Settings ?? fixedSphericalCap?.Options;
            var settings = options ?? heldBoundarySettings;
            if (refusals is { } available && available.CrossingFaces.TryGetValue(face.Index, out var crossing))
            {
                if (!TryFillLenientFace(face, surfaceFace, reverse, available.CrossingBoundaries[face.Index]!))
                    throw Unsupported(face.Index, crossing.Reason);
                return;
            }
            var periodic = planar ? default : PeriodicFaceChart.FromSurface(surfaceFace.Surface);
            var poleChart = settings is not null && !planar
                ? new SurfaceChartPoles(surfaceFace.Surface, periodic, SurfaceChartPoles.BoundaryTolerance(body, surfaceFace),
                    allowRoundoff: true)
                : null;
            var points = new List<Point2d>();
            var vertices = new List<int>();
            var byVertex = new Dictionary<int, int>();
            var byPoint = new Dictionary<Point2d, int>();
            var outgoingVertexParameters = options is not null && !planar && periodic == default && !_readAuthoredGuideTrimParameters
                ? new Dictionary<BrepVertexId, (Point2d Uv, double LiftLimit)>() : null;
            var singularVertices = outgoingVertexParameters is null ? null : ReadSingularVertices();
            Dictionary<PlanarTriangulation.Side, ChartSpan>? splitEdges = !compact && _requestBoundarySplits ? [] : null;
            var boundary = new Node[loops.Length][];
            var ends = new Point2d[loops.Length];
            var spans = settings is not null ? new ChartSpan?[loops.Length][] : null;
            List<(Point2d Parameters, double Tolerance)>? poleCandidates =
                poleChart is not null && UsesVertexToleranceForBoundaryPoles(surfaceFace) ? [] : null;
            Func<Point2d, SurfaceParameterAxis, bool>? collapsedAlong = null;
            var seamCornerRepair = options is not null && poleChart is not null && !_readAuthoredGuideTrimParameters && loops.Length == 1
                ? ReadSeamCornerRoundoff(face, loops[0], periodic) : null;
            for (var i = 0; i < loops.Length; i++)
            {
                var nodes = new List<Node>();
                List<ChartSpan?>? loopSpans = spans is not null ? [] : null;
                var first = -1;
                var last = -1;
                var previousCollapsed = false;
                var firstSpatial = false;
                var previousEnd = default(Node);
                var loop = body.GetLoop(loops[i]);
                var count = loop.TrimCount;
                for (var j = 0; j < count; j++)
                {
                    var trim = body.GetLoopTrim(new(face, false), loops[i], j);
                    var samples = ReadBoundary(face, trim, allowCollapsed: true, useSharedEdgeClock: heldBoundarySettings is not null);
                    var corrected = seamCornerRepair is { } correction && ApplySeamCornerRoundoff(correction, j, trim, samples);
                    if (!corrected && poleChart is not null && TryReadAuthoredSeamEnd(face, trim, periodic, out var alongU, out var seamEnd))
                        for (var k = 0; k < samples.Length; k++)
                        {
                            var uv = samples[k].Uv;
                            samples[k] = samples[k] with { Uv = alongU ? new(seamEnd, uv.Y) : new(uv.X, seamEnd) };
                        }
                    if (poleChart is not null)
                        for (var k = 0; k < samples.Length; k++)
                        {
                            if (!poleChart.TryNormalizeChart(samples[k].Uv, out var normalized))
                                throw Unsupported(face.Index, poleChart.FirstRefusal!.Value.Message);
                            samples[k] = samples[k] with { Uv = normalized };
                        }
                    if (j == 0)
                    {
                        first = samples[0].Vertex;
                        firstSpatial = trim.Edge.HasValue;
                    }
                    else if (last != samples[0].Vertex)
                        throw Unsupported(face.Index, "successive boundary samples do not meet");
                    if (j > 0 && !previousCollapsed && trim.Edge.HasValue)
                    {
                        var shift = periodic.TrimShift(samples[0].Uv, ends[i]);
                        var freeU = FreeAlong(previousEnd.Uv, samples[0].Uv, SurfaceParameterAxis.U);
                        var freeV = FreeAlong(previousEnd.Uv, samples[0].Uv, SurfaceParameterAxis.V);
                        var offset = new Point2d(freeU ? 0 : shift.X, freeV ? 0 : shift.Y);
                        if (offset != default)
                        {
                            for (var k = 0; k < samples.Length; k++)
                                samples[k] = samples[k] with { Uv = new(samples[k].Uv.X + offset.X, samples[k].Uv.Y + offset.Y) };
                        }
                        AddCollapsedSide(previousEnd, samples[0], freeU, freeV);
                    }
                    if (trim.Edge is { } edge && (outgoingVertexParameters is not null || poleCandidates is not null))
                    {
                        var spatial = body.GetEdge(edge);
                        var start = trim.IsReversed ? spatial.EndVertex : spatial.StartVertex;
                        if (start is { } vertex)
                        {
                            if (outgoingVertexParameters is not null && !singularVertices!.Contains(vertex))
                                samples[0] = samples[0] with { Uv = FirstOutgoingParameter(outgoingVertexParameters, vertex, samples[0], spatial.Tolerance) };
                            if (poleCandidates is not null && body.GetVertex(vertex).Tolerance is > 0 and var tolerance)
                                poleCandidates.Add((samples[0].Uv, tolerance));
                        }
                    }
                    last = samples[^1].Vertex;
                    previousEnd = samples[^1];
                    ends[i] = samples[^1].Uv;
                    previousCollapsed = trim.Edge is null;
                    // A collapsed trim can still span distinct points in a spline chart.
                    // On a promoted plane it is one UV point already supplied by the next trim.
                    var spansOnePoint = trim.SingularVertex.HasValue && samples[0].Uv == samples[^1].Uv;
                    for (var k = 0; !spansOnePoint && k < samples.Length - 1; k++)
                    {
                        nodes.Add(samples[k]);
                        loopSpans?.Add(trim.Edge is { } spatialEdge
                            ? new(new(spatialEdge.Index, trim.IsReversed ? samples.Length - 2 - k : k), trim.IsReversed, trim)
                            : null);
                    }
                }
                if (last != first || nodes.Count == 0)
                    throw Unsupported(face.Index, "the chart boundary is open or empty");
                if (firstSpatial && !previousCollapsed && AddCollapsedSide(previousEnd, nodes[0],
                        FreeAlong(previousEnd.Uv, nodes[0].Uv, SurfaceParameterAxis.U),
                        FreeAlong(previousEnd.Uv, nodes[0].Uv, SurfaceParameterAxis.V)))
                    ends[i] = nodes[0].Uv;
                // A detached slit can be just two samples. Its opposite uses constrain the same
                // segment in the triangulation without contributing an inside or outside boundary.
                var isSlit = i > 0 && nodes.Count == 2 && nodes[0].Vertex != nodes[1].Vertex &&
                    count == 2 && loop.Edges is [var outgoing, var incoming] &&
                    outgoing.Edge == incoming.Edge && outgoing.IsReversed != incoming.IsReversed;
                if (nodes.Count < 3 && !isSlit)
                {
                    const string problem = "the chart boundary has fewer than three samples";
                    if (heldBoundarySettings is not null || loopSpans is null || !loopSpans.Any(span => span.HasValue))
                        throw Unsupported(face.Index, problem);
                    foreach (var use in loopSpans)
                        if (use is { } span)
                            _requiredBoundarySplits.Add(new(span.Edge, .5));
                    _requiredBoundary ??= (face.Index, problem);
                    return;
                }
                boundary[i] = [.. nodes];
                if (spans is not null)
                    spans[i] = [.. loopSpans!];

                bool AddCollapsedSide(Node incoming, Node outgoing, bool freeU, bool freeV)
                {
                    if (!freeU && !freeV)
                        return false;
                    nodes.Add(incoming with { Uv = new(freeU ? incoming.Uv.X : outgoing.Uv.X, freeV ? incoming.Uv.Y : outgoing.Uv.Y) });
                    loopSpans?.Add(null);
                    return true;
                }
            }

            if (_snapPositions.Count != 0)
                AlignSnappedNodes(boundary, periodic.UPeriod, periodic.VPeriod);
            if (spans is not null && periodic != default && poleChart is not null)
                OpenRetracedPoles(poleChart, periodic, boundary, spans, ends, poleCandidates, settings!.ChordTolerance);
            CheckPoleRefusal();
            // The spherical chart proofs use the original samples and their authored seam.
            if (spans is not null && heldBoundarySettings is null)
            {
                // Test the authored boundary in its periodic chart before introducing a synthetic cut.
                if (periodic != default && RepairBoundary(spans, unwrapEnds: true))
                    return;
                if (!PreparePeriodicSeam(face.Index, surfaceFace.Surface, periodic, ends, ref boundary, ref spans))
                    return;
                if ((periodic == default || _seamCuts.ContainsKey(face.Index)) && RepairBoundary(spans, unwrapEnds: false))
                    return;
            }

            var rings = new int[boundary.Length][];
            for (var i = 0; i < boundary.Length; i++)
            {
                var ring = rings[i] = Array.ConvertAll(boundary[i], Index);
                if (splitEdges is null)
                    continue;
                for (var j = 0; j < ring.Length; j++)
                {
                    if (spans![i][j] is not { } span)
                        continue;
                    var (from, to) = (ring[j], ring[(j + 1) % ring.Length]);
                    splitEdges.TryAdd(PlanarTriangulation.Side.Of(from, to), span with { IsReversed = span.IsReversed ^ (from > to) });
                }
            }

            var fixedCount = vertices.Count;
            PlanarTriangulation.ChartTriangle[] triangles;
            var reducedFacets = false;
            IReadOnlyList<Point2d> vertexParameters = points;
            if (compact)
            {
                triangles = PlanarTriangulation.Triangulate(points, rings)
                    ?? throw Unsupported(face.Index, "the planar boundary constraints cannot be triangulated");
            }
            else if (refine)
            {
                var held = vertices.Select(index => _vertices[index]).Select(p => new Point3d(p.X, p.Y, p.Z)).ToArray();
                var result = new SurfaceChartRefinement(surfaceFace, _sizes!.Faces[face.Index], options!, face.Index, periodic)
                    .Run(points, held, rings, splitEdges is null ? null : RequestSplit, poleCandidates,
                        keepVertexParameters: _triangleParameters is not null, poleChart, sharedBoundaryVertices: vertices);
                triangles = result.Triangles;
                if (result.VertexParameters is not null)
                    vertexParameters = result.VertexParameters;
                foreach (var point in result.InteriorPoints)
                    vertices.Add(Add(point));
                if (result.Diagnostic is { } diagnostic)
                    _faceLimits.Add(diagnostic);
                if (result.ShapingLimit is { } shapingLimit)
                    _shapingLimits.Add(shapingLimit);
            }
            else if (options is { UseStructuredFaceGrids: true } && (!planar || options.MaximumEdgeLength.HasValue) &&
                rings.Length > 0 && !_seamCuts.ContainsKey(face.Index) &&
                TryFillStructured(surfaceFace, face.Index, points, vertices, rings, spans!, planar, poleCandidates, poleChart,
                    out var reducedStructured) is { } structured)
            {
                triangles = structured;
                reducedFacets = reducedStructured;
            }
            else if (!planar && options is { UseStructuredFaceGrids: false } && loops.Length == 1 && spans is not null &&
                poleChart is not null && !_readAuthoredGuideTrimParameters && !_seamCuts.ContainsKey(face.Index) &&
                TryFillPeriodicSplineBand(surfaceFace, face, loops[0], periodic, points, vertices, rings, spans, poleCandidates,
                    poleChart, reverse, out var periodicBand, out var periodicReduction))
            {
                triangles = periodicBand;
                reducedFacets = periodicReduction;
            }
            else if (settings is { UseStructuredFaceGrids: false } && rings.Length == 1 && spans is not null &&
                !_seamCuts.ContainsKey(face.Index) &&
                TryReadWholeSphereSeam(surfaceFace, face, loops[0], periodic, points, vertices, rings[0], spans[0],
                    poleCandidates, settings.ChordTolerance, out var spherePoles, out var weldedSphere))
            {
                // The meridian alone has no area in its spatial quotient. Keep its samples and fill the opened chart.
                if (settings.MaximumInteriorPointsPerFace == 0 ||
                    !TryCommitPeriodicGrid(surfaceFace, face.Index, points, vertices, rings, spans, poleCandidates, spherePoles,
                        weldedSphere, out triangles, out reducedFacets, requireInterior: true, fixedSphereSettings: fixedSphereSettings))
                    throw Unsupported(face.Index, "the whole spherical chart needs interior samples within the face budget");
                if (fixedVoidSphereCenter is { } center && !HasSphericalFacetOrientation(center, vertices, triangles, reverse, outward: false))
                    throw Unsupported(face.Index, "the spherical void chart cannot certify inward-facing facets");
            }
            else if (pocketSphere is { } pocket && rings.Length == 1 && spans is not null && poleChart is not null)
            {
                // A boundary-only diagonal between the two chart copies can weld onto an existing seam span.
                if (pocket.Settings.MaximumInteriorPointsPerFace == 0 ||
                    !TryReadPocketSphereRing(surfaceFace, pocket, poleChart, points, vertices, rings[0], spans[0], out var welded) ||
                    !TryCommitPeriodicGrid(surfaceFace, face.Index, points, vertices, rings, spans, poleCandidates, poleChart,
                        welded, out triangles, out reducedFacets, requireInterior: true, fixedSphereSettings: pocket.Settings) ||
                    !HasSphericalFacetOrientation(pocket.Center, vertices, triangles, reverse, outward: true))
                    throw Unsupported(face.Index, "the pocketed spherical chart cannot certify its held boundary and interior");
            }
            else if (fixedSphericalCap is { } hemisphere && rings.Length == 1 && spans is not null && poleChart is not null)
            {
                if (!TryReadSphericalCapRing(surfaceFace, hemisphere, poleChart, periodic, points, vertices, rings[0], spans[0],
                        poleCandidates, out var welded) ||
                    !(TryCommitCoarseFixedSphericalCap(surfaceFace, face.Index, hemisphere, points, vertices, rings, spans,
                          poleCandidates, welded, reverse, out triangles, out reducedFacets) ||
                      TryCommitPeriodicGrid(surfaceFace, face.Index, points, vertices, rings, spans, poleCandidates, poleChart,
                          welded, out triangles, out reducedFacets, requireInterior: true, fixedSphereSettings: hemisphere.Options)) ||
                    !HasSphericalFacetOrientation(hemisphere.Center, vertices, triangles, reverse, outward: true))
                    throw Unsupported(face.Index, "the spherical cap chart cannot certify its held boundary and interior");
            }
            else if (heldBoundarySettings is not null)
                throw Unsupported(face.Index, "the UV boundary is outside the supported face layouts");
            else if (!planar && options is { UseFaceSizing: true, UseStructuredFaceGrids: false } &&
                !_seamCuts.ContainsKey(face.Index) && spans is not null &&
                TryFillSizedConeBoundary(surfaceFace, periodic, points, vertices, rings, spans) is { } coneFan)
            {
                triangles = coneFan;
                reducedFacets = true;
            }
            else
            {
                triangles = PlanarTriangulation.Triangulate(points, rings)
                    ?? throw Unsupported(face.Index, "the planar boundary constraints cannot be triangulated");
                if (!planar && rings.Length == 1 && spans is not null && periodic != default &&
                    TryImproveAdaptiveSphericalCap(face, surfaceFace, loops[0], periodic, points, vertices, rings, spans,
                        poleCandidates, reverse, triangles, out var improved, out var reducedCap))
                {
                    triangles = improved;
                    reducedFacets = reducedCap;
                }
            }

            CheckPoleRefusal();
            if (periodic != default && spans is not null)
            {
                var collisions = FindPeriodicBoundarySideCollisions(rings, spans, vertices, triangles);
                // An unstructured diagonal across an authored band can cap its two rims after welding.
                // Reuse the structured face grid to join the rims without changing their shared samples.
                if (!refine && options is { UseStructuredFaceGrids: false } && rings.Length == 1 &&
                    !_seamCuts.ContainsKey(face.Index) && surfaceFace.SurfaceLabel is (ConeFaceLabel or CylinderFaceLabel))
                {
                    if (spans[0].Any(span => !span.HasValue))
                    {
                        if (collisions is not null && surfaceFace.SurfaceLabel is ConeFaceLabel &&
                            !_readAuthoredGuideTrimParameters &&
                            options is { MaximumEdgeLength: not null, MaximumInteriorPointsPerFace: > 0 } &&
                            TryRecoverApexConeSeam(surfaceFace, face, loops[0], periodic, points, vertices, rings, spans,
                                collisions, poleCandidates, out var apex, out var apexReduction))
                        {
                            triangles = apex;
                            reducedFacets = apexReduction;
                            collisions = null;
                        }
                    }
                    else if (collisions is not null &&
                        StructuredFaceGrid.TryCreate(Array.ConvertAll(rings[0], index => points[index])) is not null &&
                        TryFillStructured(surfaceFace, face.Index, points, vertices, rings, spans, planar, poleCandidates, poleChart,
                            out var reducedRetry) is { } retry)
                    {
                        CheckPoleRefusal();
                        triangles = retry;
                        reducedFacets = reducedRetry;
                        collisions = FindPeriodicBoundarySideCollisions(rings, spans, vertices, triangles);
                    }
                    else if (surfaceFace.SurfaceLabel is ConeFaceLabel && !_readAuthoredGuideTrimParameters &&
                        options is { MaximumInteriorPointsPerFace: > 0 })
                    {
                        if (TryRecoverClippedConeSeam(surfaceFace, face.Index, periodic, points, vertices, rings, spans, triangles,
                            collisions, poleCandidates, out var clipped, out var clippedReduction, out var openQuotient))
                        {
                            triangles = clipped;
                            reducedFacets = clippedReduction;
                            collisions = null;
                        }
                        else if (openQuotient)
                            throw Unsupported(face.Index, "the clipped conical chart cannot retain a connected welded boundary");
                    }
                }
                if (!refine && collisions is { } splineCollisions && loops.Length == 1 && rings.Length == 1 &&
                    options is { UseStructuredFaceGrids: false } && !_readAuthoredGuideTrimParameters &&
                    !_seamCuts.ContainsKey(face.Index) &&
                    TryRecoverSplineApexSeam(surfaceFace, face, loops[0], periodic, points, vertices, rings, spans,
                        splineCollisions, poleCandidates, reverse, out var splineApex, out var splineReduction))
                {
                    triangles = splineApex;
                    reducedFacets = splineReduction;
                    collisions = null;
                }
                if (collisions is not null)
                {
                    if (heldBoundarySettings is not null)
                        throw Unsupported(face.Index, "a periodic chart diagonal coincides with a sampled boundary side");
                    foreach (var span in collisions)
                        _requiredBoundarySplits.Add(new(span, .5));
                    _requiredBoundary ??= (face.Index, "a periodic chart diagonal coincides with a sampled boundary side");
                    return;
                }
            }
            var triangleStart = _triangles.Count;
            List<int>? coincidentFixedFacets = null;
            foreach (var triangle in triangles)
            {
                var a = CoincidentRoot(vertices[triangle.A]);
                var b = CoincidentRoot(vertices[triangle.B]);
                var c = CoincidentRoot(vertices[triangle.C]);
                // A pole or periodic seam can name the same spatial node at two chart points.
                if (a == b || b == c || c == a)
                {
                    reducedFacets = true;
                    continue;
                }
                if (spans is not null && HasCoincidentFixedCorners(fixedCount, triangle, a, b, c))
                    (coincidentFixedFacets ??= []).Add(_triangles.Count);
                _triangles.Add(reverse ? new(a, c, b, face.Index) : new(a, b, c, face.Index));
                if (_triangleParameters is not null)
                    _triangleParameters.Add(TriangleParameters.Ordered(vertexParameters[triangle.A], vertexParameters[triangle.B],
                        vertexParameters[triangle.C], reverse));
            }
            if (reducedFacets && spans is not null && coincidentFixedFacets is null &&
                !FollowsReducedBoundary(rings, spans, vertices, triangles))
                throw Unsupported(face.Index, "the triangulation does not follow its sampled boundary after facet reduction");
            if (coincidentFixedFacets is not null && spans is not null)
                (_fixedFacetFaces ??= []).Add(new(face.Index, triangleStart, _triangles.Count, rings, spans, vertices,
                    triangles, fixedCount, coincidentFixedFacets));

            HashSet<BrepVertexId> ReadSingularVertices()
            {
                var singular = new HashSet<BrepVertexId>();
                var faceUse = new BrepFaceUse(face, false);
                foreach (var loop in loops)
                    for (var trimIndex = 0; trimIndex < body.GetLoop(loop).TrimCount; trimIndex++)
                        if (body.GetLoopTrim(faceUse, loop, trimIndex).SingularVertex is { } vertex)
                            singular.Add(vertex);
                return singular;
            }

            Point2d FirstOutgoingParameter(Dictionary<BrepVertexId, (Point2d Uv, double LiftLimit)> firstParameters,
                BrepVertexId vertex, Node sample, double edgeTolerance)
            {
                var uv = sample.Uv;
                var chordReach = ((RoundedInterval)options!.ChordTolerance).TightMultiply(10).Low;
                var liftLimit = ((RoundedInterval)Math.Max(chordReach, 1e-6)).TightAdd(edgeTolerance).Low;
                if (firstParameters.TryAdd(vertex, (uv, liftLimit)))
                    return uv;

                // Verify the authored lifts before replacing one of their chart positions.
                var (first, firstLimit) = firstParameters[vertex];
                if (first == uv || !AgreesWithinChartRoundoff(first.X, uv.X) || !AgreesWithinChartRoundoff(first.Y, uv.Y))
                    return uv;

                var u = new RoundedInterval(Math.Min(first.X, uv.X), Math.Max(first.X, uv.X));
                var v = new RoundedInterval(Math.Min(first.Y, uv.Y), Math.Max(first.Y, uv.Y));
                var fixedPoint = _vertices[sample.Vertex];
                var held = new RoundedVector3d(new Point3d(fixedPoint.X, fixedPoint.Y, fixedPoint.Z));
                return ProvesChartJoin(first, firstLimit, uv, liftLimit, u, v, held) ? first : uv;
            }

            static bool AgreesWithinChartRoundoff(double first, double next) =>
                Math.Abs(first - next) <= 1e-9 * Math.Max(1, Math.Max(Math.Abs(first), Math.Abs(next)));

            bool ProvesChartJoin(Point2d first, double firstLimit, Point2d incoming, double incomingLimit,
                RoundedInterval u, RoundedInterval v, RoundedVector3d held)
            {
                try
                {
                    // The retained chart position must also fit the receiving edge's held sample.
                    return IsLiftNearHeld(first, Math.Min(firstLimit, incomingLimit), held) &&
                        IsLiftNearHeld(incoming, incomingLimit, held) &&
                        SurfaceCertification.TryEncloseNormal(surfaceFace.Surface, u, v, reversed: false, out _, includeBothLimits: true);
                }
                catch (Exception error) when (IsGeometryRefusal(error))
                {
                    return false;
                }
            }

            bool IsLiftNearHeld(Point2d uv, double limit, RoundedVector3d held)
            {
                if (!(limit >= 0 && double.IsFinite(limit)) || !surfaceFace.Surface.TryGetPointBounds(uv, out var point))
                    return false;
                var lift = new RoundedVector3d(new(point.Min.X, point.Max.X), new(point.Min.Y, point.Max.Y), new(point.Min.Z, point.Max.Z));
                return (lift - held).ScaledLength().High <= limit;
            }

            int Index(Node node)
            {
                if (planar && byVertex.TryGetValue(node.Vertex, out var index))
                    return index;
                if (byPoint.TryGetValue(node.Uv, out index))
                {
                    var other = vertices[index];
                    if (_vertices[other] != _vertices[node.Vertex])
                        throw Unsupported(face.Index, "distinct spatial samples coincide in the face chart");
                    var a = CoincidentRoot(other);
                    var b = CoincidentRoot(node.Vertex);
                    if (a != b)
                        _coincident[Math.Max(a, b)] = Math.Min(a, b);
                    if (planar)
                        byVertex.Add(node.Vertex, index);
                    return index;
                }
                index = points.Count;
                if (planar)
                    byVertex.Add(node.Vertex, index);
                byPoint.Add(node.Uv, index);
                points.Add(node.Uv);
                vertices.Add(node.Vertex);
                return index;
            }

            void RequestSplit(PlanarTriangulation.Side side, double fraction)
            {
                if (splitEdges!.TryGetValue(side, out var span))
                    _requestedSplits.Add(new(span.Edge, span.IsReversed ? 1 - fraction : fraction));
            }

            bool FreeAlong(Point2d from, Point2d to, SurfaceParameterAxis axis)
            {
                var period = axis == SurfaceParameterAxis.U ? periodic.UPeriod : periodic.VPeriod;
                if (period == 0 || Math.Abs(Along(from, axis) - Along(to, axis)) <= 1e-11 * period)
                    return false;
                collapsedAlong ??= poleChart!.BindReach(settings!.ChordTolerance, null);
                return collapsedAlong(from, axis) && collapsedAlong(to, axis);
            }

            void CheckPoleRefusal()
            {
                if (poleChart?.FirstRefusal is { } refusal)
                    throw Unsupported(face.Index, refusal.Message);
            }

            bool RepairBoundary(ChartSpan?[][] uses, bool unwrapEnds)
            {
                var needed = RequestBoundaryRepairs(face, boundary, uses, poleChart, poleCandidates, periodic, unwrapEnds);
                CheckPoleRefusal();
                if (needed)
                    _crossingFace ??= face.Index;
                return needed;
            }
        }

        private PlanarTriangulation.ChartTriangle[]? TryFillStructured(BrepFace support, int face,
            List<Point2d> points, List<int> vertices, int[][] rings, ChartSpan?[][] spans, bool planar,
            IReadOnlyList<(Point2d Parameters, double Tolerance)>? poleCandidates, SurfaceChartPoles? poleChart,
            out bool reducedFacets, BrepTessellationOptions? fixedSphereSettings = null)
        {
            reducedFacets = false;
            var surface = support.Surface;
            var evaluator = TessellationSurfaceChart.AuthoredEvaluator(support);
            var active = surface.ActiveSurfaceBounds;
            var originalPoints = points;
            var settings = options ?? fixedSphereSettings!;
            if (points.Any(p => !active.Contains(p)))
            {
                if (support.SurfaceLabel is not CylinderFaceLabel)
                    return null;
                // STEP trim conversion can leave a held seam sample a few ULPs outside its cylindrical patch.
                // Keep the sample's spatial vertex and reject changes that merge distinct chart nodes.
                points = points.ConvertAll(p => SurfaceChartPoles.ClampEndpointRoundoff(p, active));
                if (points.Any(p => !active.Contains(p)))
                {
                    var reach = Math.Min(body.Tolerance, settings.ChordTolerance);
                    if (support.Tolerance > 0)
                        reach = Math.Min(reach, support.Tolerance);
                    for (var i = 0; i < points.Count; i++)
                    {
                        if (active.Contains(points[i]))
                            continue;
                        if (!TryMatchCylinderSeam(support, originalPoints[i], Spatial(i), reach, out var seam))
                            return null;
                        points[i] = seam;
                    }
                }
                if (points.Distinct().Count() != points.Count)
                    return null;
            }
            var tolerance = new MeshTolerance(settings.ChordTolerance, settings.FacetAngleRadians);
            var length = Math.Min(settings.MaximumEdgeLength ?? double.PositiveInfinity,
                _sizes?.Faces[face].MaximumLength ?? double.PositiveInfinity);
            double? maximumLength = double.IsFinite(length) ? length : null;
            var budget = Math.Min(settings.MaximumInteriorPointsPerFace, StructuredFaceGrid.MaximumGridPoints);
            Vector2d? speed = null;
            var order = rings.Length == 1 ? rings[0] : null;
            if (points.Count == 0)
                return null;
            var contour = order is null ? null : Array.ConvertAll(order, i => points[i]);
            var grid = contour is null ? null : StructuredFaceGrid.TryCreate(contour);
            var bounds = grid?.Domain ?? new Bounds2d(points.Min(p => p.X), points.Min(p => p.Y),
                points.Max(p => p.X), points.Max(p => p.Y));
            FaceGridDivision? division = null;
            if ((grid is not null || budget > 0) && bounds.Width > 0 && double.IsFinite(bounds.Width) &&
                bounds.Height > 0 && double.IsFinite(bounds.Height))
                division = new(evaluator, bounds, tolerance, maximumLength, contour is null ? points : contour);
            var result = grid is null ? null : division?.CreateRectangularGrid(grid, budget);
            if (result is null && budget > 0 && order is not null)
            {
                var spatial = Array.ConvertAll(order, Spatial);
                result = CoonsFaceGrid.TryCreate(contour!, spatial, Speed(), budget, length, Fine);
            }
            if (result is null && budget > 0 && division is not null &&
                division.Lines(SurfaceParameterAxis.U) is { } us && division.Lines(SurfaceParameterAxis.V) is { } vs)
            {
                order = null;
                var metric = Speed();
                // mesher/mod.rs::plan_or_fill excludes lengthwise patch cuts on every curved face
                // without a clear lattice site. A strip curved across still needs its trimmed grid.
                var stripSites = !planar && double.IsFinite(length)
                    ? points.ConvertAll(p => new Point2d((p.X - bounds.Min.X) * metric.X, (p.Y - bounds.Min.Y) * metric.Y))
                    : null;
                var room = stripSites is null || InteriorLattice.HasRoom(stripSites, rings, length);
                if (planar ? rings.Length == 1 : room)
                {
                    var spatial = Enumerable.Range(0, points.Count).Select(Spatial).ToArray();
                    result = FaceChartPatchMesher.TryCreate(points, rings, spatial, us, vs, metric, length,
                        support.Plane is not null, budget, Fine, Evaluate, RefinePatch);
                }
                if (result is null && (room || us.Length > 2 && vs.Length > 2))
                {
                    var traces = FaceChartTraces.FromBoundary(points, rings, metric, maximumLength is { } h ? .25 * h : 0);
                    var traceSpans = Array.ConvertAll(traces, t => t.Span);
                    result = TrimmedFaceGrid.TryCreate(points, rings, us, vs, metric, traceSpans, budget);
                }
                if (result is null && !room)
                {
                    // A strip with no retained cells still needs the curved sag pass on its boundary fill.
                    if (PlanarTriangulation.Triangulate(stripSites!, rings) is not { } strip)
                        return null;
                    result = new([], strip);
                }
            }
            if (result is null || result.Interior.Length > budget)
                return null;
            var firstInterior = points.Count;
            BrepFaceRefinementLimit? sagLimit = null;
            var removedFacets = false;
            if (!planar)
            {
                var boundary = order is null ? points.ToArray() : Array.ConvertAll(order, i => points[i]);
                var held = order is null ? Enumerable.Range(0, points.Count).Select(Spatial).ToArray() :
                    Array.ConvertAll(order, Spatial);
                if (held.Distinct().Count() != held.Length)
                {
                    var retained = result.Triangles.Where(t => !Collapsed(t.A, t.B) && !Collapsed(t.B, t.C) && !Collapsed(t.C, t.A)).ToArray();
                    removedFacets = retained.Length != result.Triangles.Length;
                    if (removedFacets)
                    {
                        // Check the authored sides of the chosen layout before sag runs on its surviving facets.
                        // Interior samples have unique indices and are never read as fixed boundary positions.
                        var coverageVertices = new List<int>(vertices);
                        for (var i = 0; i < result.Interior.Length; i++)
                            coverageVertices.Add(_vertices.Count + i);
                        var mapped = order is null ? retained : Array.ConvertAll(retained, MapTriangle);
                        if (!FollowsReducedBoundary(rings, spans, coverageVertices, mapped))
                        {
                            var distinct = result.Triangles.Any(t => DistinctCoincident(t.A, t.B) ||
                                DistinctCoincident(t.B, t.C) || DistinctCoincident(t.C, t.A));
                            var reduction = distinct ? "reducing coincident fixed samples" : "facet reduction";
                            throw Unsupported(face, $"the triangulation does not follow its sampled boundary after {reduction}");
                        }
                    }
                    result = result with { Triangles = retained };
                }
                var sag = new StructuredMeshSag(ReadSample,
                    poleChart!.BindReach(settings.ChordTolerance, poleCandidates));
                if (sag.Apply(boundary, held, result, settings.ChordTolerance, budget - result.Interior.Length) is not { } refined)
                    return null;
                result = refined.Grid;
                sagLimit = sag.MeasureLimit(face, boundary, held, refined, settings.ChordTolerance, division?.Thinning);

                bool Collapsed(int a, int b) => a < held.Length && b < held.Length && held[a] == held[b];

                bool DistinctCoincident(int a, int b) => Collapsed(a, b) &&
                    CoincidentRoot(vertices[Map(a)]) != CoincidentRoot(vertices[Map(b)]);
            }

            var interior = new Point3d[result.Interior.Length];
            for (var i = 0; i < interior.Length; i++)
            {
                if (Evaluate(result.Interior[i]) is not { } point)
                    return null;
                interior[i] = point;
            }

            if (!ReferenceEquals(originalPoints, points))
                for (var i = 0; i < firstInterior; i++)
                    originalPoints[i] = points[i];
            originalPoints.AddRange(result.Interior);
            foreach (var point in interior)
                vertices.Add(Add(point));
            if (sagLimit is { } diagnostic)
                _faceLimits.Add(diagnostic);
            reducedFacets = removedFacets;
            if (order is null)
                return result.Triangles;
            return Array.ConvertAll(result.Triangles, MapTriangle);

            int Map(int local) => order is null ? local : local < order.Length ? order[local] : firstInterior + local - order.Length;

            PlanarTriangulation.ChartTriangle MapTriangle(PlanarTriangulation.ChartTriangle t) =>
                new(Map(t.A), Map(t.B), Map(t.C));

            Vector2d Speed() => speed ??= support.Plane is { } plane
                ? new(plane.AxisU.Length, plane.AxisV.Length)
                : _sizes?.Faces[face].MeanSpeed ?? SurfaceMeshSizing.MeasureFace(surface, measureCurvature: false).Speed;

            Point3d Spatial(int index)
            {
                var p = _vertices[vertices[index]];
                return new(p.X, p.Y, p.Z);
            }

            bool Fine(Point2d a, Point2d b) => !a.IsFinite || !b.IsFinite ||
                SurfaceGridSubdivision.IsSegmentFine(evaluator, a, b, tolerance, maximumLength);

            Point3d? Evaluate(Point2d uv)
            {
                if (!active.Contains(uv))
                    return null;
                try
                {
                    var point = evaluator.Evaluate(uv.X, uv.Y);
                    return point.IsFinite ? point : null;
                }
                catch (ArithmeticException)
                {
                    return null;
                }
            }

            StructuredMeshSag.Sample? ReadSample(Point2d uv)
            {
                if (!active.Contains(uv))
                    return null;
                try
                {
                    var (point, u, v) = evaluator.EvaluateWithDerivatives(uv.X, uv.Y);
                    if (!point.IsFinite)
                        return null;
                    var cross = u.Cross(v);
                    return new(point, cross.TryGetLengthAndDirection(out var magnitude, out var normal) && magnitude > 1e-9 ? normal : null);
                }
                catch (ArithmeticException)
                {
                    return null;
                }
            }

            FaceChartGrid? RefinePatch(List<Point2d> chart, Point3d[] spatial, int[][] loops, int remaining)
            {
                var patchOptions = new BrepTessellationOptions(settings.ChordTolerance, settings.FacetAngleRadians, maximumLength)
                {
                    MaximumInteriorPointsPerFace = remaining,
                    MinimumTriangleAngleRadians = 25 * Math.PI / 180,
                };
                try
                {
                    var patch = new SurfaceChartRefinement(support, new(length, Speed()), patchOptions, face)
                        .Run(chart, spatial, loops, requestSplit: null, poleCandidates: null, keepVertexParameters: true, poleChart);
                    return new(patch.VertexParameters![chart.Count..], patch.Triangles);
                }
                catch (Exception error) when (error is NotSupportedException or ArithmeticException or ArgumentException)
                {
                    return null;
                }
            }
        }

        private bool RequestBoundaryRepairs(BrepFaceId face, Node[][] boundary, ChartSpan?[][] spans, SurfaceChartPoles? poleChart,
            List<(Point2d Parameters, double Tolerance)>? candidates, PeriodicFaceChart periodic, bool unwrapEnds)
        {
            var chords = new List<BoundaryChordIntersections.Chord>();
            var uses = new List<ChordUse>();
            for (var loop = 0; loop < boundary.Length; loop++)
            {
                var row = boundary[loop];
                for (var j = 0; j < row.Length; j++)
                {
                    if (spans[loop][j] is not { } span)
                        continue;
                    var (a, b) = (row[j], row[(j + 1) % row.Length]);
                    chords.Add(new(a.Uv, b.Uv, a.Vertex, b.Vertex));
                    uses.Add(new(loop, j, span));
                }
            }

            Func<Point2d, SurfaceParameterAxis, bool>? collapsed = null;
            var crossings = BoundaryChordIntersections.Find(chords, _vertices, periodic.UPeriod, periodic.VPeriod,
                poleChart is null ? null : AtPole, unwrapEnds).ToArray();
            if (crossings.Length > 0 && periodic == default && !unwrapEnds)
                CaptureLenientBoundary(face, boundary, spans, uses, crossings);
            if (_requestBoundarySnaps)
            {
                foreach (var at in crossings.Select(e => e.At).Distinct())
                    if (FindSnap(uses[at], boundary, spans) is { } snap)
                        _requestedSnaps.Add(snap);
            }
            else
            {
                foreach (var crossing in crossings)
                {
                    var at = uses[crossing.At].Span;
                    var other = uses[crossing.Other].Span;
                    var end = crossing.OtherEnd is { } i ? other.Edge.Start + (other.IsReversed ? 1 - i : i) : (int?)null;
                    // Faces can locate the same intersection at differently rounded fractions. The first face sets it.
                    _boundaryCrossings.TryAdd(new(at.Edge, other.Edge, end), new(at.Edge, at.IsReversed ? 1 - crossing.Fraction : crossing.Fraction));
                }
            }
            return crossings.Length != 0;

            bool AtPole(Point2d p)
            {
                collapsed ??= poleChart!.BindReach(options!.ChordTolerance, candidates);
                return collapsed(p, SurfaceParameterAxis.U) || collapsed(p, SurfaceParameterAxis.V);
            }
        }

        private BoundarySnap? FindSnap(ChordUse target, Node[][] boundary, ChartSpan?[][] spans)
        {
            var (edgeIndex, segment) = target.Span.Edge;
            var edge = body.GetEdge(new(edgeIndex));
            var (indices, fractions) = _edges[edgeIndex];
            var start = Position(indices[segment]);
            var end = Position(indices[segment + 1]);
            var low = fractions![segment];
            var high = fractions[segment + 1];
            var lowParameter = edge.Interval.Evaluate(low);
            var highParameter = edge.Interval.Evaluate(high);
            var tolerance = options!.ChordTolerance;
            var closest = double.PositiveInfinity;
            BoundarySnap? best = null;
            for (var loop = 0; loop < boundary.Length; loop++)
            {
                var row = boundary[loop];
                var uses = spans[loop];
                for (var i = 0; i < row.Length; i++)
                {
                    if (uses[i]?.Edge.Edge == edgeIndex || uses[(i + row.Length - 1) % row.Length]?.Edge.Edge == edgeIndex)
                        continue;
                    var point = Position(row[i].Vertex);
                    if (!BoundaryTouch.TryProject(point, start, end, tolerance, out var local, out var distance) || distance >= closest)
                        continue;
                    var fraction = double.Lerp(low, high, local);
                    var parameter = edge.Interval.Evaluate(fraction);
                    if (!(fraction > low && fraction < high && parameter > lowParameter && parameter < highParameter) ||
                        indices.Any(index => Position(index) == point))
                        continue;
                    if (loop == target.Loop && BoundaryTouch.WouldFoldLoop(row.Length, target.Start, i, tolerance,
                            site => row[site].Uv, site => Position(row[site].Vertex)))
                        continue;
                    closest = distance;
                    best = new(edgeIndex, new(fraction, parameter, point, IsSnapped: true));
                }
            }
            return best;
        }

        private static void AlignSnappedNodes(Node[][] boundary, double uPeriod, double vPeriod)
        {
            var snapped = boundary.SelectMany(row => row).Where(node => node.IsSnapped).Select(node => node.Vertex).ToHashSet();
            if (snapped.Count == 0)
                return;
            var partners = boundary.SelectMany(row => row).Where(node => !node.IsSnapped && snapped.Contains(node.Vertex))
                .ToLookup(node => node.Vertex, node => node.Uv);
            foreach (var row in boundary)
            {
                for (var i = 0; i < row.Length; i++)
                {
                    var node = row[i];
                    if (!node.IsSnapped || !partners.Contains(node.Vertex))
                        continue;
                    var uv = partners[node.Vertex].MinBy(p => double.Hypot(p.X - node.Uv.X, p.Y - node.Uv.Y));
                    row[i] = node with { Uv = new(PeriodicFaceChart.NearestCopy(uv.X, node.Uv.X, uPeriod),
                        PeriodicFaceChart.NearestCopy(uv.Y, node.Uv.Y, vPeriod)) };
                }
            }

        }

        private Node[][]? ReadQuadrilateralSides(BrepFaceId face, BrepLoopId loop)
        {
            var count = body.GetLoop(loop).TrimCount;
            if (count == 4)
                return [ReadBoundary(face, loop, 0), ReadBoundary(face, loop, 1),
                    ReadBoundary(face, loop, 2), ReadBoundary(face, loop, 3)];

            var starts = new List<int>(4);
            for (var i = 0; i < count; i++)
            {
                var previous = (i + count - 1) % count;
                if (!ContinuesSide(body.GetLoopTrim(new(face, false), loop, previous),
                                   body.GetLoopTrim(new(face, false), loop, i)))
                    starts.Add(i);
            }
            if (starts.Count != 4)
                return null;
            var sides = new Node[4][];
            for (var i = 0; i < sides.Length; i++)
            {
                var first = starts[i];
                var last = i == sides.Length - 1 ? starts[0] + count : starts[i + 1];
                var nodes = new List<Node>();
                for (var j = first; j < last; j++)
                {
                    var piece = ReadBoundary(face, loop, j % count);
                    if (nodes.Count == 0)
                        nodes.AddRange(piece);
                    else
                    {
                        if (nodes[^1].Vertex != piece[0].Vertex)
                            throw Unsupported(face.Index, "subdivided side samples do not meet");
                        nodes.AddRange(piece.Skip(1));
                    }
                }
                sides[i] = [.. nodes];
            }
            return sides;
        }

        private bool ContinuesSide(BrepTrim before, BrepTrim after)
        {
            if (before.Edge is not { } left || after.Edge is not { } right ||
                before.IsReversed != after.IsReversed || left == right)
                return false;
            var a = body.GetEdge(left);
            var b = body.GetEdge(right);
            if (before.IsReversed)
                (a, b) = (b, a);
            if (a.Interval.Max != b.Interval.Min || a.EndVertex is not { } joint || b.StartVertex != joint)
                return false;
            return SameSplineSupport(a.Curve, b.Curve);
        }

        private bool TryFillQuadrilateral(BrepFaceId id, BrepFace face, Node[][] sides, bool reverse)
        {
            var south = sides[0];
            var east = sides[1];
            var north = sides[2];
            var west = sides[3];
            Array.Reverse(north);
            Array.Reverse(west);
            if (south.Length != north.Length || east.Length != west.Length ||
                south[0].Vertex != west[0].Vertex || south[^1].Vertex != east[0].Vertex ||
                north[0].Vertex != west[^1].Vertex || north[^1].Vertex != east[^1].Vertex)
                return false;
            // The constrained fill can keep the authored side incidences for a later weld.
            if (options is not null && HasDistinctSamplesAtSamePosition(sides))
                return false;

            var torusSettings = ReadWholeTorusGridSettings(face, sides);
            var seedInterior = (long)(west.Length - 2) * (south.Length - 2);
            if (torusSettings is not null && seedInterior > torusSettings.MaximumInteriorPointsPerFace)
                throw Unsupported(id.Index, "the whole toroidal chart needs interior samples within the face budget");

            var grid = new Node[west.Length, south.Length];
            for (var y = 0; y < west.Length; y++)
            {
                var t = (double)y / (west.Length - 1);
                for (var x = 0; x < south.Length; x++)
                {
                    var s = (double)x / (south.Length - 1);
                    grid[y, x] = y == 0 ? south[x] : y == west.Length - 1 ? north[x]
                        : x == 0 ? west[y] : x == south.Length - 1 ? east[y]
                        : PlaceInterior(s, t, south[x].Uv, north[x].Uv, west[y].Uv, east[y].Uv);
                }
            }
            if (torusSettings is not null && TryRefineWholeTorusGrid(id, face, grid, reverse, torusSettings, (int)seedInterior))
                return true;
            for (var y = 1; y < west.Length; y++)
                for (var x = 1; x < south.Length; x++)
                {
                    Triangle(id, reverse, grid[y - 1, x - 1], grid[y - 1, x], grid[y, x]);
                    Triangle(id, reverse, grid[y - 1, x - 1], grid[y, x], grid[y, x - 1]);
                }
            return true;

            Node PlaceInterior(double s, double t, Point2d bottom, Point2d top, Point2d left, Point2d right)
            {
                // Transfinite interpolation respects the four UV boundary traces.
                var lower = Lerp(south[0].Uv, south[^1].Uv, s);
                var upper = Lerp(north[0].Uv, north[^1].Uv, s);
                var corners = Lerp(lower, upper, t);
                var columns = Lerp(left, right, s);
                var rows = Lerp(bottom, top, t);
                var uv = new Point2d(columns.X + rows.X - corners.X, columns.Y + rows.Y - corners.Y);
                return new(uv, Add(face.Surface.Evaluate(uv.X, uv.Y)));
            }
        }

        private Node[] ReadBoundary(BrepFaceId face, BrepLoopId loop, int index, bool allowCollapsed = false)
            => ReadBoundary(face, body.GetLoopTrim(new(face, false), loop, index), allowCollapsed);

        private Node[] ReadBoundary(BrepFaceId face, BrepTrim trim, bool allowCollapsed, bool useSharedEdgeClock = false)
        {
            if (allowCollapsed && trim.SingularVertex is { } pole)
            {
                var vertex = TopologicalVertex(pole);
                return [new(body.EvaluateParameterTrim(trim, 0), vertex), new(body.EvaluateParameterTrim(trim, 1), vertex)];
            }
            if (trim.Edge is not { } edge)
                throw Unsupported(face.Index, "the boundary trim is outside the supported face layouts");
            var sampled = SampleEdge(edge);
            var (samples, fractions) = sampled;
            var fixedParameters = options is null ? sampled.Parameters : null;
            _splitSamples.TryGetValue(edge.Index, out var extra);
            var result = new Node[samples.Length];
            var intrinsic = trim with { IsReversed = false };
            for (var i = 0; i < result.Length; i++)
            {
                var source = trim.IsReversed ? samples.Length - 1 - i : i;
                var point = _readAuthoredGuideTrimParameters
                    ? ReadGuidedBoundaryUv(face, intrinsic, sampled.Parameters![source], samples[source])
                    : fixedParameters is not null
                        ? ReadAuthoredGuideUv(intrinsic.ParameterCurve, fixedParameters[source])
                    : fractions is null
                        ? body.EvaluateParameterTrim(useSharedEdgeClock ? intrinsic : trim,
                            (double)(useSharedEdgeClock ? source : i) / (result.Length - 1))
                        : body.EvaluateParameterTrim(intrinsic, fractions[source]);
                var snapped = extra is not null && extra.TryGetValue(fractions![source], out var sample) && sample.IsSnapped;
                result[i] = new(point, samples[source], snapped);
            }
            return result;
        }

        private SampledEdge SampleEdge(BrepEdgeId id)
        {
            if (!_edges[id.Index].Vertices.IsDefault)
                return _edges[id.Index];
            var edge = body.GetEdge(id);
            if (options is not null)
                return _edges[id.Index] = SampleAdaptive(id, edge, options);
            if (edge.Curve is Polyline3d polyline && SampleUniformPolyline(id, edge, polyline) is { } corners)
                return _edges[id.Index] = corners;
            return _edges[id.Index] = SampleUniform(edge);
        }

        private SampledEdge SampleUniform(BrepEdge edge)
        {
            var count = IsAffineSegment(edge.Curve) ? 1 : curvedEdgeSegments;
            var indices = ImmutableArray.CreateBuilder<int>(checked(count + 1));
            for (var i = 0; i <= count; i++)
            {
                var parameter = edge.Interval.Evaluate((double)i / count);
                var vertex = i == 0 ? edge.StartVertex : i == count ? edge.EndVertex : null;
                indices.Add(vertex is { } endpoint ? TopologicalVertex(endpoint) :
                    Add(edge.Curve.Evaluate(parameter, i == count ? SplineKnotSide.Left : SplineKnotSide.Right)));
            }
            return new(indices.MoveToImmutable(), null);
        }

        private SampledEdge? SampleUniformPolyline(BrepEdgeId id, BrepEdge edge, Polyline3d polyline)
        {
            var interval = edge.Interval;
            if (interval.Min < polyline.DomainStart || interval.Max > polyline.DomainEnd)
                return null;
            var nextCorner = Math.Floor(interval.Min) + 1;
            if (!(nextCorner < interval.Max))
                return null;

            var uniformCount = checked(curvedEdgeSegments + 1);
            var stations = ReadFixedPolylineStations(edge, nextCorner);
            var uses = body.GetRadialEdgeUses(id);
            double[]? parameters = null;
            if (!uses.IsEmpty)
            {
                var merged = stations.ToArray();
                if (!HasFixedPlanarPolylineTrims(id, edge, polyline, uses, merged))
                    return null;
                stations = merged;
                parameters = new double[merged.Length];
            }

            return AppendFixedPolylineSamples(polyline, stations, parameters?.Length ?? uniformCount, parameters);
        }

        private SampledEdge AppendFixedPolylineSamples(Polyline3d polyline, IEnumerable<FixedPolylineStation> stations,
            int capacity, double[]? parameters)
        {
            var indices = ImmutableArray.CreateBuilder<int>(capacity);
            foreach (var station in stations)
            {
                if (parameters is not null)
                    parameters[indices.Count] = station.Parameter;
                indices.Add(station.Vertex is { } endpoint ? TopologicalVertex(endpoint) :
                    Add(ReadFixedPolylinePosition(polyline, station)));
            }
            return new(indices.ToImmutable(), null) { Parameters = parameters };
        }

        private SampledEdge SampleAdaptive(BrepEdgeId id, BrepEdge edge, BrepTessellationOptions settings)
        {
            if (_strictEdgeReads is { } readings)
            {
                // Assign shared vertices and replay edge failures only at the first use in plan order.
                var reading = readings[id.Index];
                readings[id.Index] = default;
                if (reading.DeferredFailure is { } failure)
                    ExceptionDispatchInfo.Throw(failure);
                if (reading.Nodes is { } ready)
                    return AppendAdaptiveSamples(edge, ready, reading.Limit);
            }
            var nodes = ReadAdaptiveSamples(id, edge, settings, out var limit);
            return AppendAdaptiveSamples(edge, nodes, limit);
        }

        private AdaptiveEdgeRead[] ReadAdaptiveEdges(IEnumerable<int> indices, BrepTessellationOptions settings, bool deferFailures)
        {
            var result = new AdaptiveEdgeRead[_edges.Length];
            Parallel.ForEach(indices, new ParallelOptions { MaxDegreeOfParallelism = settings.MaximumPlanningDegreeOfParallelism }, ReadAt);
            return result;

            void ReadAt(int index)
            {
                var id = new BrepEdgeId(index);
                try
                {
                    var nodes = ReadAdaptiveSamples(id, body.GetEdge(id), settings, out var limit);
                    result[index] = new(nodes, limit);
                }
                catch (Exception error) when (deferFailures || IsGeometryRefusal(error))
                {
                    result[index] = deferFailures ? new(null, null, DeferredFailure: error) : new(null, null, Refusal: error.Message);
                }
            }
        }

        private readonly record struct AdaptiveEdgeRead(AdaptiveEdgeSampling.EdgeSample[]? Nodes, BrepEdgeSamplingLimit? Limit,
            Exception? DeferredFailure = null, string? Refusal = null);

        private AdaptiveEdgeSampling.EdgeSample[] ReadAdaptiveSamples(BrepEdgeId id, BrepEdge edge,
            BrepTessellationOptions settings, out BrepEdgeSamplingLimit? limit, BrepTessellationOptions? edgeOptions = null)
        {
            settings = edgeOptions ?? _relaxedEdgeOptions?.GetValueOrDefault(id.Index) ?? settings;
            Point3d? start = edge.StartVertex is { } front ? body.GetVertex(front).Point : null;
            Point3d? end = edge.EndVertex is { } back ? body.GetVertex(back).Point : null;
            var maximum = _sizes?.Edges[id.Index] ?? settings.MaximumEdgeLength ?? double.PositiveInfinity;
            // Native type evidence chooses the sampling path. Older unmarked edges keep their affine chord behavior.
            var isLine = edge.IsNativeBareLine ?? CanUseSampledChordForSplit(edge, start, end);
            var nodes = AdaptiveEdgeSampling.Sample(edge, settings, start, end, maximum, id.Index, isLine, out limit);
            if (_splitSamples.TryGetValue(id.Index, out var extra))
            {
                nodes = nodes.Concat(extra.Values).OrderBy(sample => sample.Fraction).ToArray();
                // A new chord midpoint can fall in a finer part of the size field.
                if (settings.MaximumEdgeLengthAt is not null)
                    nodes = AdaptiveEdgeSampling.Sample(edge, settings, start, end, maximum, id.Index, isLine, out limit, nodes);
            }
            return _guideStations.TryGetValue(id.Index, out var stations)
                ? AdaptiveEdgeSampling.AddParameterStations(edge, nodes, stations, id.Index)
                : nodes;
        }

        // An unmarked affine spline uses the held chord when its evaluated endpoints agree with its vertices.
        private static bool CanUseSampledChordForSplit(BrepEdge edge, Point3d? start, Point3d? end) =>
            edge.Curve is LineSegment3d or Line3d ||
            IsAffineSegment(edge.Curve) &&
            (start is null || edge.Curve.Evaluate(edge.Interval.Min, SplineKnotSide.Right) == start.Value) &&
            (end is null || edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left) == end.Value);

        private SampledEdge AppendAdaptiveSamples(BrepEdge edge, AdaptiveEdgeSampling.EdgeSample[] nodes, BrepEdgeSamplingLimit? limit)
        {
            if (limit is { } warning)
                _samplingLimits.Add(warning);

            var fractions = new double[nodes.Length];
            var indices = ImmutableArray.CreateBuilder<int>(nodes.Length);
            for (var i = 0; i < nodes.Length; i++)
            {
                var vertex = i == 0 ? edge.StartVertex : i == nodes.Length - 1 ? edge.EndVertex : null;
                indices.Add(vertex is { } endpoint ? TopologicalVertex(endpoint) : AddBoundaryPoint(nodes[i].Point));
                fractions[i] = nodes[i].Fraction;
            }
            return new(indices.MoveToImmutable(), fractions)
            {
                Parameters = _readAuthoredGuideTrimParameters ? Array.ConvertAll(nodes, node => node.Parameter) : null,
            };
        }

        private bool AddSplitSamples(IEnumerable<EdgeSplit> requests, bool exact,
            Dictionary<int, SortedDictionary<double, AdaptiveEdgeSampling.EdgeSample>>? stations = null)
        {
            stations ??= _splitSamples;
            var rebuild = false;
            foreach (var group in requests.OrderBy(split => split.Span.Edge).ThenBy(split => split.Span.Start)
                         .ThenBy(split => split.Fraction).GroupBy(split => split.Span.Edge))
            {
                var edge = body.GetEdge(new(group.Key));
                var (vertices, fractions) = _edges[group.Key];
                var sampleChord = edge.IsNativeBareLine ??
                    (exact && CanUseSampledChordForSplit(edge, Position(vertices[0]), Position(vertices[^1])));
                stations.TryGetValue(group.Key, out var extra);
                var (fits, added) = TryCommitBoundarySplitBatch(vertices.Length, ReadCandidates(), ref extra);
                if (added)
                {
                    stations[group.Key] = extra!;
                    rebuild = true;
                }
                if (!fits && exact)
                {
                    var reason = $"Edge {group.Key} would exceed the node limit of {AdaptiveEdgeSampling.MaxSamples} for a required boundary split";
                    if (refusals is null)
                        throw new NotSupportedException($"Cannot tessellate the required boundary split. {reason}.");
                    foreach (var use in body.GetRadialEdgeUses(new(group.Key)))
                        rebuild |= refusals.Faces.TryAdd(use.Face.Index, new(use.Face.Index, group.Key, reason));
                }

                IEnumerable<AdaptiveEdgeSampling.EdgeSample> ReadCandidates()
                {
                    var previousStart = -1;
                    var previous = 0d;
                    Coordinate3? previousPosition = null;
                    foreach (var split in group)
                    {
                        var first = split.Span.Start;
                        var start = fractions![first];
                        var end = fractions[first + 1];
                        var fraction = double.Lerp(start, end, split.Fraction);
                        var near = exact ? 0 : (end - start) * 1e-6;
                        if (!(fraction - (first == previousStart ? previous : start) > near && end - fraction > near))
                            continue;
                        var parameter = edge.Interval.Evaluate(fraction);
                        if (!(parameter > edge.Interval.Evaluate(start) && parameter < edge.Interval.Evaluate(end)))
                            continue;
                        Point3d sample;
                        try
                        {
                            sample = sampleChord ? ChordPoint() : edge.Curve.Evaluate(parameter);
                        }
                        catch (ArithmeticException)
                        {
                            // Keep the existing chord if an added sample cannot be evaluated.
                            continue;
                        }
                        var point = new Coordinate3(sample.X, sample.Y, sample.Z);
                        if (!sample.IsFinite || point == _vertices[vertices[first]] || point == _vertices[vertices[first + 1]] ||
                            first == previousStart && point == previousPosition)
                            continue;
                        previousStart = first;
                        previous = fraction;
                        previousPosition = point;
                        yield return new(fraction, parameter, sample);

                        Point3d ChordPoint()
                        {
                            var a = _vertices[vertices[first]];
                            var b = _vertices[vertices[first + 1]];
                            return new(double.Lerp(a.X, b.X, split.Fraction), double.Lerp(a.Y, b.Y, split.Fraction),
                                double.Lerp(a.Z, b.Z, split.Fraction));
                        }
                    }
                }
            }
            return rebuild;
        }

        private bool AddSnappedSamples()
        {
            var changed = false;
            foreach (var group in _requestedSnaps.OrderBy(snap => snap.Edge).ThenBy(snap => snap.Sample.Fraction).GroupBy(snap => snap.Edge))
            {
                var count = _edges[group.Key].Vertices.Length;
                if (!_splitSamples.TryGetValue(group.Key, out var extra))
                    _splitSamples.Add(group.Key, extra = []);
                foreach (var (_, sample) in group)
                {
                    if (count >= AdaptiveEdgeSampling.MaxSamples)
                        break;
                    if (!extra.TryAdd(sample.Fraction, sample))
                        continue;
                    _snapPositions.Add(new(sample.Point.X, sample.Point.Y, sample.Point.Z));
                    count++;
                    changed = true;
                }
            }
            return changed;
        }

        private int TopologicalVertex(BrepVertexId vertex)
        {
            var index = _topologicalVertices[vertex.Index];
            return index >= 0 ? index : _topologicalVertices[vertex.Index] = AddBoundaryPoint(body.GetVertex(vertex).Point);
        }

        private int AddBoundaryPoint(Point3d point)
        {
            var coordinates = new Coordinate3(point.X, point.Y, point.Z);
            if (!_snapPositions.Contains(coordinates))
                return Add(point);
            if (_snapVertices.TryGetValue(coordinates, out var index))
                return index;
            // Only positions selected by the contact repair are shared across spatial edges here.
            _snapVertices.Add(coordinates, index = Add(point));
            return index;
        }

        private Point3d Position(int index)
        {
            var point = _vertices[index];
            return new(point.X, point.Y, point.Z);
        }

        private int Add(Point3d point)
        {
            if (!double.IsFinite(point.X) || !double.IsFinite(point.Y) || !double.IsFinite(point.Z))
                throw new ArithmeticException("A tessellation point is nonfinite.");
            var index = _vertices.Count;
            _vertices.Add(new(point.X, point.Y, point.Z));
            return index;
        }

        private void Triangle(BrepFaceId face, bool reverse, Node a, Node b, Node c)
        {
            var area = (b.Uv.X - a.Uv.X) * (c.Uv.Y - a.Uv.Y) - (b.Uv.Y - a.Uv.Y) * (c.Uv.X - a.Uv.X);
            if (!(area > 0 && double.IsFinite(area)) || a.Vertex == b.Vertex || b.Vertex == c.Vertex || c.Vertex == a.Vertex)
                throw Unsupported(face.Index, "the UV layout folds or collapses a triangle");
            _triangles.Add(reverse ? new(a.Vertex, c.Vertex, b.Vertex, face.Index) : new(a.Vertex, b.Vertex, c.Vertex, face.Index));
            _triangleParameters?.Add(TriangleParameters.Ordered(a.Uv, b.Uv, c.Uv, reverse));
        }
    }

    private static bool IsAffineSegment(ICurve3d curve) => curve switch
    {
        LineSegment3d or Line3d => true,
        BSplineCurve { Degree: 1, ControlPoints.Length: 2 } spline =>
            spline.Weights.IsEmpty || spline.Weights[0] == spline.Weights[1],
        HomogeneousBSplineCurve { Degree: 1, ControlPoints.Length: 2 } spline =>
            spline.ControlPoints[0].Weight != 0 && spline.ControlPoints[0].Weight == spline.ControlPoints[1].Weight,
        _ => false,
    };

    private static bool SameSplineSupport(ICurve3d a, ICurve3d b) => (a, b) switch
    {
        (BSplineCurve x, BSplineCurve y) => x.Degree == y.Degree && x.Knots.SequenceEqual(y.Knots) &&
            x.ControlPoints.SequenceEqual(y.ControlPoints) && x.Weights.SequenceEqual(y.Weights),
        (HomogeneousBSplineCurve x, HomogeneousBSplineCurve y) => x.Degree == y.Degree &&
            x.Knots.SequenceEqual(y.Knots) && x.ControlPoints.SequenceEqual(y.ControlPoints),
        _ => false,
    };

    private static Point2d Lerp(Point2d first, Point2d second, double t) =>
        new(double.Lerp(first.X, second.X, t), double.Lerp(first.Y, second.Y, t));

    private static NotSupportedException Unsupported(int face, string reason) => new($"Cannot tessellate face {face}: {reason}.");

    private readonly record struct Node(Point2d Uv, int Vertex, bool IsSnapped = false);
    private readonly record struct SampledEdge(ImmutableArray<int> Vertices, double[]? Fractions)
    {
        internal double[]? Parameters { get; init; }
    }

    private readonly record struct EdgeSpan(int Edge, int Start);

    private readonly record struct ChartSpan(EdgeSpan Edge, bool IsReversed, BrepTrim Trim);

    private readonly record struct ChordUse(int Loop, int Start, ChartSpan Span);

    private readonly record struct CrossingSpans(EdgeSpan At, EdgeSpan Other, int? OtherEnd);

    private readonly record struct EdgeSplit(EdgeSpan Span, double Fraction);

    private readonly record struct BoundarySnap(int Edge, AdaptiveEdgeSampling.EdgeSample Sample);
}
